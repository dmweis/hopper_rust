use super::AzureVoiceStyle;
use crate::error::HopperResult;

pub struct SpeechService {}

impl SpeechService {
    pub async fn new(
        _eleven_labs_api_key: String,
        _cache_dir_path: Option<String>,
        _audio_repository_path: Option<String>,
    ) -> anyhow::Result<SpeechService> {
        Ok(SpeechService {})
    }

    pub async fn play_sound(&self, _sound_name: &str) -> HopperResult<()> {
        Ok(())
    }

    pub async fn play_mp3(&self, _data: Vec<u8>) -> HopperResult<()> {
        Ok(())
    }

    pub async fn play_random_sound(&self) -> HopperResult<()> {
        Ok(())
    }

    pub async fn say_astromech(&self, _phrase: &str) -> HopperResult<()> {
        Ok(())
    }

    pub async fn random_astromech_noise(&self, _length: u32) -> HopperResult<()> {
        Ok(())
    }

    #[deprecated(note = "Use say_eleven_with_default_voice")]
    pub async fn say_azure(&self, text: &str) -> HopperResult<()> {
        self.say_eleven_with_default_voice(text)
            .await
            .map_err(crate::error::HopperError::TtsError)
    }

    #[deprecated(note = "Use say_eleven_with_default_voice. The style argument is ignored.")]
    pub async fn say_azure_with_style(
        &self,
        text: &str,
        _style: AzureVoiceStyle,
    ) -> HopperResult<()> {
        self.say_eleven_with_default_voice(text)
            .await
            .map_err(crate::error::HopperError::TtsError)
    }

    pub async fn say_eleven_with_default_voice(&self, _text: &str) -> anyhow::Result<()> {
        Ok(())
    }

    pub async fn say_eleven(&self, _text: &str, _voice_name: &str) -> anyhow::Result<()> {
        Ok(())
    }

    pub async fn start_eleven_labs_voice_stream(
        &self,
        _voice_name: &str,
    ) -> anyhow::Result<StreamingSession> {
        Ok(StreamingSession)
    }

    pub async fn say_eleven_with_voice_id(
        &self,
        _text: &str,
        _voice_id: &str,
    ) -> anyhow::Result<()> {
        Ok(())
    }

    pub async fn say_home_speak(&self, _text: &str) -> anyhow::Result<()> {
        Ok(())
    }

    pub async fn wait_until_sound_ends(&self) {}

    pub async fn pause(&self) {}

    pub async fn resume(&self) {}

    pub async fn stop(&self) {}

    pub async fn volume(&self, _volume: f32) {}
}

pub struct StreamingSession;

impl StreamingSession {
    pub async fn send_chunk(&mut self, _text: &str) -> anyhow::Result<()> {
        Ok(())
    }

    pub async fn finish(&mut self) -> anyhow::Result<()> {
        Ok(())
    }
}
