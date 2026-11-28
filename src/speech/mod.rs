// Handle compiling without alsa for cross compilation

#[cfg(feature = "audio")]
mod audio_cache;
#[cfg(feature = "audio")]
mod audio_repository;
#[cfg(feature = "audio")]
mod speech_service;

#[cfg(feature = "audio")]
mod eleven_labs_client;

#[cfg(feature = "audio")]
pub use speech_service::SpeechService;

#[cfg(feature = "audio")]
pub use eleven_labs_client::ElevenLabsTtsClient;

#[cfg(not(feature = "audio"))]
mod fake_speech_service;

#[cfg(not(feature = "audio"))]
pub use fake_speech_service::SpeechService;

/// Jessica, a premade ElevenLabs voice (the free API plan can't use library voices)
///
/// Voice arguments accept a voice id, an exact voice name or a short name like "Jessica"
pub const DEFAULT_ELEVEN_LABS_VOICE_NAME: &str = "cgSgspJ2msm6clMCkdW9";

/// Legacy styles accepted by the deprecated speech methods and ignored by ElevenLabs.
#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize, Default)]
pub enum AzureVoiceStyle {
    #[default]
    Plain,
    Angry,
    Cheerful,
    Sad,
}
