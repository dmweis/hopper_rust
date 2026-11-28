use super::audio_repository::AudioRepository;
use super::AzureVoiceStyle;
use super::{audio_cache::AudioCache, eleven_labs_client::StreamingSession};
use crate::face::animations::Animation;
use crate::{
    error::{HopperError, HopperResult},
    ioc_container::IocContainer,
};
use sha2::{Digest, Sha256};
use std::{collections::HashMap, fs::File, io::Cursor, sync::Arc, thread};
use tokio::sync::{
    mpsc::{channel, Receiver, Sender},
    Mutex as TokioMutex,
};
use tracing::*;
use zenoh::prelude::r#async::*;
use zenoh::Session as ZenohSession;

use rodio::cpal::traits::{DeviceTrait, HostTrait};

// Used to invalidate old cache
const AZURE_FORMAT_VERSION: u32 = 3;

fn hash_azure_tts(
    text: &str,
    voice: &azure_tts::VoiceSettings,
    format: azure_tts::AudioFormat,
    style: AzureVoiceStyle,
) -> String {
    let mut hasher = Sha256::new();
    hasher.update(text);
    hasher.update(&voice.name);
    hasher.update(&voice.language);
    hasher.update(format.as_string());
    hasher.update([style as u8]);
    hasher.update(AZURE_FORMAT_VERSION.to_be_bytes());
    // Turning it into json to hash is a hack.
    // TODO: hash the type not the json
    hasher.update(serde_json::to_string(&voice.gender).unwrap());
    let hashed = hasher.finalize();
    let hashed = hashed
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect::<String>();
    format!("{}-{}", voice.name, hashed)
}

fn hash_eleven_labs_tts(text: &str, voice_id: &str) -> String {
    let mut hasher = Sha256::new();
    hasher.update(text);
    hasher.update(voice_id);
    hasher.update(super::eleven_labs_client::TTS_MODEL);
    hasher.update(AZURE_FORMAT_VERSION.to_be_bytes());
    let hashed = hasher.finalize();
    let hashed = hashed
        .iter()
        .map(|byte| format!("{byte:02x}"))
        .collect::<String>();
    format!("eleven-{}", hashed)
}

/// Resolve a voice by exact name, by short name (premade voices are named like
/// "Jessica - Playful, Bright, Warm") or treat it as a voice id
fn resolve_voice_id(voice_name_to_voice_id_table: &HashMap<String, String>, voice: &str) -> String {
    if let Some(voice_id) = voice_name_to_voice_id_table.get(voice) {
        return voice_id.clone();
    }
    if let Some((_, voice_id)) = voice_name_to_voice_id_table
        .iter()
        .find(|(name, _)| name.split(" - ").next() == Some(voice))
    {
        return voice_id.clone();
    }
    voice.to_owned()
}

enum AudioPlayerCommand {
    Play(Box<dyn Playable>),
    Pause,
    Resume,
    Stop,
    Volume(f32),
    WaitUntilSoundEnds(tokio::sync::oneshot::Sender<()>),
}

/// Select the first audio output device that contains "CARD=Device" in its name
/// This is a hack to select the USB audio device on the raspberry pi
/// Based on https://github.com/RustAudio/rodio/blob/4973f330e07be8480c35f145c9da84dc60e2184c/src/stream.rs#L57
// `DeviceTrait::name` is deprecated in favour of `description()`, but the USB-audio
// selection on the Pi matches against the exact ALSA device name ("CARD=Device"),
// so we keep using `name()` to preserve that behaviour.
#[allow(deprecated)]
fn select_output_device() -> anyhow::Result<rodio::MixerDeviceSink> {
    let host_ids = rodio::cpal::available_hosts();
    for host_id in host_ids {
        let host = rodio::cpal::host_from_id(host_id).unwrap();
        info!("Found audio host {}", host_id.name());
        let output_devices = host.devices().unwrap();
        for device in output_devices {
            let device_name = device.name().unwrap_or_default();
            if device_name.contains("CARD=Device") {
                if let Ok(sink) =
                    rodio::DeviceSinkBuilder::from_device(device).and_then(|b| b.open_stream())
                {
                    return Ok(sink);
                }
                // matched device failed to open, fall back to the default device
                return Ok(rodio::DeviceSinkBuilder::open_default_sink()?);
            }
        }
    }
    anyhow::bail!("No audio output device found");
}

fn audio_player_loop(receiver: &mut Receiver<AudioPlayerCommand>) -> HopperResult<()> {
    // This is the default output stream, but it doesn't ALWAYS work on the raspberry pi
    // let (_output_stream, output_stream_handle) = rodio::OutputStream::try_default()
    //     .map_err(|_| HopperError::FailedToCreateAudioOutputStream)?;

    let device_sink =
        select_output_device().map_err(|_| HopperError::FailedToCreateAudioOutputStream)?;

    let sink = rodio::Player::connect_new(device_sink.mixer());
    while let Some(command) = receiver.blocking_recv() {
        match command {
            AudioPlayerCommand::Play(sound) => {
                sink.append(
                    rodio::Decoder::new(sound).map_err(|_| HopperError::FailedToDecodeAudioFile)?,
                );
            }
            AudioPlayerCommand::Pause => {
                info!("Pausing audio");
                sink.pause()
            }
            AudioPlayerCommand::Resume => {
                info!("Resuming audio");
                sink.play()
            }
            AudioPlayerCommand::Stop => {
                info!("Stopping audio");
                warn!("Ignoring stop because it destroys the sink");
                // sink.stop()
            }
            AudioPlayerCommand::Volume(volume) => {
                info!("Settings volume to {}", volume);
                sink.set_volume(volume)
            }
            AudioPlayerCommand::WaitUntilSoundEnds(sender) => {
                debug!("Waiting until sound ends");
                while !sink.empty() {
                    sink.sleep_until_end();
                }
                debug!("Sound ended");
                _ = sender.send(());
            }
        }
    }
    warn!("Audio player loop exiting");

    Ok(())
}

fn create_player() -> Sender<AudioPlayerCommand> {
    let (sender, receiver) = channel(100);
    thread::spawn(move || {
        let mut receiver = receiver;
        loop {
            // This may miss on sender being dead. But if sender is dead we have bigger issues
            if let Err(e) = audio_player_loop(&mut receiver) {
                error!("Audio player loop failed with {}", e);
            }
        }
    });
    sender
}

pub struct SpeechService {
    azure_speech_client: TokioMutex<azure_tts::VoiceService>,
    eleven_labs_client: super::eleven_labs_client::ElevenLabsTtsClient,
    voice_name_to_voice_id_table: std::collections::HashMap<String, String>,
    audio_cache: Option<AudioCache>,
    audio_repository: Option<AudioRepository>,
    azure_voice: azure_tts::VoiceSettings,
    azure_audio_format: azure_tts::AudioFormat,
    audio_sender: Sender<AudioPlayerCommand>,
}

pub trait Playable: std::io::Read + std::io::Seek + Send + Sync {}

impl Playable for Cursor<Vec<u8>> {}
impl Playable for File {}

/// Jessica, a premade ElevenLabs voice (the free API plan can't use library voices)
///
/// Voice arguments accept a voice id, an exact voice name or a short name like "Jessica"
pub const DEFAULT_ELEVEN_LABS_VOICE_NAME: &str = "cgSgspJ2msm6clMCkdW9";

impl SpeechService {
    pub async fn new(
        azure_subscription_key: String,
        eleven_labs_api_key: String,
        cache_dir_path: Option<String>,
        audio_repository_path: Option<String>,
    ) -> anyhow::Result<SpeechService> {
        let azure_speech_client =
            azure_tts::VoiceService::new(&azure_subscription_key, azure_tts::Region::uksouth);
        let azure_speech_client = TokioMutex::new(azure_speech_client);

        let eleven_labs_client =
            super::eleven_labs_client::ElevenLabsTtsClient::new(eleven_labs_api_key);

        // ElevenLabs is optional: an invalid key shouldn't stop hopper from starting
        let voice_name_to_voice_id_table = match eleven_labs_client.voices().await {
            Ok(voices) => voices.name_to_id_table(),
            Err(error) => {
                warn!("Failed to load ElevenLabs voices, ElevenLabs TTS unavailable: {error:#}");
                Default::default()
            }
        };

        let audio_cache = match cache_dir_path {
            Some(path) => Some(AudioCache::new(path)?),
            None => None,
        };

        let audio_sender = create_player();

        let audio_repository = match audio_repository_path {
            Some(path) => Some(AudioRepository::new(path)?),
            None => None,
        };

        Ok(SpeechService {
            azure_speech_client,
            eleven_labs_client,
            voice_name_to_voice_id_table,
            audio_cache,
            audio_repository,
            azure_voice: azure_tts::EnUsVoices::SaraNeural.to_voice_settings(),
            azure_audio_format: azure_tts::AudioFormat::Audio48khz192kbitrateMonoMp3,
            audio_sender,
        })
    }

    async fn play(&self, data: Box<dyn Playable>) {
        self.audio_sender
            .send(AudioPlayerCommand::Play(data))
            .await
            .unwrap();
    }

    async fn say_azure_with_voice(
        &self,
        text: &str,
        voice: &azure_tts::VoiceSettings,
        style: AzureVoiceStyle,
    ) -> HopperResult<()> {
        info!("Using {:?} style", &style);
        let mut segments = vec![
            azure_tts::VoiceSegment::silence(
                azure_tts::SilenceAttributeType::Sentenceboundary,
                "50ms".to_owned(),
            ),
            azure_tts::VoiceSegment::silence(
                azure_tts::SilenceAttributeType::Tailing,
                "25ms".to_owned(),
            ),
            azure_tts::VoiceSegment::silence(
                azure_tts::SilenceAttributeType::Leading,
                "25ms".to_owned(),
            ),
        ];
        let contents = match style {
            AzureVoiceStyle::Plain => azure_tts::VoiceSegment::plain(text),
            AzureVoiceStyle::Angry => {
                azure_tts::VoiceSegment::with_expression(text, azure_tts::Style::Angry)
            }
            AzureVoiceStyle::Sad => {
                azure_tts::VoiceSegment::with_expression(text, azure_tts::Style::Sad)
            }
            AzureVoiceStyle::Cheerful => {
                azure_tts::VoiceSegment::with_expression(text, azure_tts::Style::Cheerful)
            }
        };
        segments.push(contents);

        let sound: Box<dyn Playable> = if let Some(ref audio_cache) = self.audio_cache {
            let file_key = hash_azure_tts(text, voice, self.azure_audio_format, style);
            if let Some(file) = audio_cache.get(&file_key) {
                info!("Using cached value with key {}", file_key);
                file
            } else {
                info!("Writing new file with key {}", file_key);
                let data = self
                    .azure_speech_client
                    .lock()
                    .await
                    .synthesize_segments(segments, voice, self.azure_audio_format)
                    .await?;
                audio_cache.set(&file_key, data.clone())?;
                Box::new(Cursor::new(data))
            }
        } else {
            let data = self
                .azure_speech_client
                .lock()
                .await
                .synthesize_segments(segments, voice, self.azure_audio_format)
                .await?;
            Box::new(Cursor::new(data))
        };
        self.play(sound).await;
        Ok(())
    }

    pub async fn play_sound(&self, sound_name: &str) -> HopperResult<()> {
        info!("Playing sound {}", sound_name);
        if let Some(ref audio_repository) = self.audio_repository {
            if let Some(data) = audio_repository.load(sound_name) {
                self.play(data).await;
            } else {
                error!("No sound found with name {}", sound_name);
            }
        } else {
            error!("No audio repository configured");
        }
        Ok(())
    }

    pub async fn play_mp3(&self, data: Vec<u8>) -> HopperResult<()> {
        let boxed = Box::new(Cursor::new(data));
        self.play(boxed).await;
        Ok(())
    }

    pub async fn play_random_sound(&self) -> HopperResult<()> {
        if let Some(ref audio_repository) = self.audio_repository {
            if let Some((sound, path)) = audio_repository.random_file_recursive() {
                info!("Playing random sound {:?}", path);
                self.play(sound).await;
            } else {
                error!("No sounds found");
            }
        } else {
            error!("No audio repository configured");
        }
        Ok(())
    }

    pub async fn say_astromech(&self, phrase: &str) -> HopperResult<()> {
        let mut sounds = vec![];
        if let Some(ref audio_repository) = self.audio_repository {
            for letter in phrase.to_ascii_lowercase().chars() {
                if letter.is_ascii_alphabetic() {
                    let lookup = format!("astromech/{}.wav", letter);
                    if let Some(data) = audio_repository.load(&lookup) {
                        sounds.push(data);
                    } else {
                        error!("No sound found with name {}", lookup);
                    }
                }
            }
        } else {
            error!("No audio repository configured");
        }
        for sound in sounds {
            // send manually to prevent dropping
            self.play(sound).await;
        }
        Ok(())
    }

    pub async fn random_astromech_noise(&self, length: u32) -> HopperResult<()> {
        let mut sounds = vec![];
        if let Some(ref audio_repository) = self.audio_repository {
            for _ in 0..length {
                if let Some(sound) = audio_repository.random_file_from_dir("astromech") {
                    sounds.push(sound);
                }
            }
        }

        for sound in sounds {
            self.play(sound).await;
        }
        Ok(())
    }

    pub async fn say_azure(&self, text: &str) -> HopperResult<()> {
        // This cloning here is lame...
        self.say_azure_with_voice(text, &self.azure_voice.clone(), AzureVoiceStyle::Plain)
            .await
    }

    pub async fn say_azure_with_style(
        &self,
        text: &str,
        style: AzureVoiceStyle,
    ) -> HopperResult<()> {
        // This cloning here is lame...
        self.say_azure_with_voice(text, &self.azure_voice.clone(), style)
            .await
    }

    pub async fn say_eleven_with_default_voice(&self, text: &str) -> anyhow::Result<()> {
        self.say_eleven(text, DEFAULT_ELEVEN_LABS_VOICE_NAME)
            .await?;
        Ok(())
    }

    pub async fn say_eleven(&self, text: &str, voice_name: &str) -> anyhow::Result<()> {
        let voice_id = self.resolve_voice_id(voice_name);
        info!("Using voice id {} for voice {}", voice_id, voice_name);
        self.say_eleven_with_voice_id(text, &voice_id).await?;
        Ok(())
    }

    /// Resolve an exact voice name, a short name or a voice id to a voice id
    fn resolve_voice_id(&self, voice: &str) -> String {
        resolve_voice_id(&self.voice_name_to_voice_id_table, voice)
    }

    pub async fn start_eleven_labs_voice_stream(
        &self,
        voice_name: &str,
    ) -> anyhow::Result<StreamingSession> {
        let voice_id = self.resolve_voice_id(voice_name);
        let (session, mut audio_sample_receiver) = self
            .eleven_labs_client
            .start_streaming_session(&voice_id)
            .await?;

        tokio::spawn(async move {
            while let Some(audio_file_contents) = audio_sample_receiver.recv().await {
                // these unwraps are not great
                IocContainer::global_instance()
                    .service::<crate::face::FaceController>()
                    .unwrap()
                    .set_temporary_animation(Animation::SpeakingRandom(crate::face::driver::CYAN))
                    .unwrap();
                IocContainer::global_instance()
                    .service::<SpeechService>()
                    .unwrap()
                    .play_mp3(audio_file_contents)
                    .await
                    .unwrap();
            }
            IocContainer::global_instance()
                .service::<SpeechService>()
                .unwrap()
                .wait_until_sound_ends()
                .await;
            IocContainer::global_instance()
                .service::<crate::face::FaceController>()
                .unwrap()
                .clear_temporary_animation()
                .unwrap();
        });

        Ok(session)
    }

    pub async fn say_eleven_with_voice_id(&self, text: &str, voice_id: &str) -> anyhow::Result<()> {
        let sound: Box<dyn Playable> = if let Some(ref audio_cache) = self.audio_cache {
            let file_key = hash_eleven_labs_tts(text, voice_id);
            if let Some(file) = audio_cache.get(&file_key) {
                info!("Using cached value with key {}", file_key);
                file
            } else {
                info!("Writing new file with key {}", file_key);
                let data = self.eleven_labs_client.tts(text, voice_id).await?;
                let sound: Box<dyn Playable> = Box::new(Cursor::new(data.to_vec()));
                audio_cache.set(&file_key, data.to_vec())?;
                sound
            }
        } else {
            let data = self.eleven_labs_client.tts(text, voice_id).await?;
            Box::new(Cursor::new(data.to_vec()))
        };
        self.play(sound).await;
        Ok(())
    }

    /// Say using the home speak speaker system
    pub async fn say_home_speak(&self, text: &str) -> anyhow::Result<()> {
        IocContainer::global_instance()
            .service::<Arc<ZenohSession>>()?
            // hardcoded path for my zenoh to mqtt relay
            .put("z_home_speak/say/eleven/voice/Natasha", text)
            .res()
            .await
            .map_err(HopperError::ZenohError)?;
        Ok(())
    }

    pub async fn wait_until_sound_ends(&self) {
        let (sender, receiver) = tokio::sync::oneshot::channel();
        self.audio_sender
            .send(AudioPlayerCommand::WaitUntilSoundEnds(sender))
            .await
            .unwrap();
        _ = receiver.await;
    }

    pub async fn pause(&self) {
        self.audio_sender
            .send(AudioPlayerCommand::Pause)
            .await
            .unwrap();
    }

    pub async fn resume(&self) {
        self.audio_sender
            .send(AudioPlayerCommand::Resume)
            .await
            .unwrap();
    }

    pub async fn stop(&self) {
        self.audio_sender
            .send(AudioPlayerCommand::Stop)
            .await
            .unwrap();
    }

    pub async fn volume(&self, volume: f32) {
        self.audio_sender
            .send(AudioPlayerCommand::Volume(volume))
            .await
            .unwrap();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn voices() -> HashMap<String, String> {
        HashMap::from([
            (
                "Jessica - Playful, Bright, Warm".to_owned(),
                "cgSgspJ2msm6clMCkdW9".to_owned(),
            ),
            ("Natasha".to_owned(), "iTTlV0bQ5wdFRnDfhGDW".to_owned()),
        ])
    }

    #[test]
    fn resolves_exact_name() {
        assert_eq!(
            resolve_voice_id(&voices(), "Natasha"),
            "iTTlV0bQ5wdFRnDfhGDW"
        );
    }

    #[test]
    fn resolves_short_name_of_premade_voice() {
        assert_eq!(
            resolve_voice_id(&voices(), "Jessica"),
            "cgSgspJ2msm6clMCkdW9"
        );
    }

    #[test]
    fn passes_voice_id_through_even_without_voice_table() {
        assert_eq!(
            resolve_voice_id(&HashMap::new(), DEFAULT_ELEVEN_LABS_VOICE_NAME),
            "cgSgspJ2msm6clMCkdW9"
        );
    }
}
