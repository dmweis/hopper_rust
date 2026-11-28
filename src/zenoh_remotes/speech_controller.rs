use crate::error::HopperError;
use crate::speech::SpeechService;
use crate::zenoh_remotes::topic_consts::{
    SPEECH_PLAY_SOUND_RANDOM_SUBSCRIBER, SPEECH_PLAY_SOUND_SUBSCRIBER,
    SPEECH_SAY_ASTROMECH_RANDOM_SUBSCRIBER, SPEECH_SAY_ASTROMECH_SUBSCRIBER, SPEECH_SAY_SUBSCRIBER,
};
use std::sync::Arc;
use tokio::select;
use tracing::*;
use zenoh::Session;

pub async fn start_speech_controller(
    speech_service: Arc<SpeechService>,
    zenoh_session: Arc<Session>,
) -> anyhow::Result<()> {
    let say_command_subscriber = zenoh_session
        .declare_subscriber(SPEECH_SAY_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let say_astromech_command_subscriber = zenoh_session
        .declare_subscriber(SPEECH_SAY_ASTROMECH_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let random_astromech_command = zenoh_session
        .declare_subscriber(SPEECH_SAY_ASTROMECH_RANDOM_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let play_sound_command_subscriber = zenoh_session
        .declare_subscriber(SPEECH_PLAY_SOUND_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let random_sound_subscriber = zenoh_session
        .declare_subscriber(SPEECH_PLAY_SOUND_RANDOM_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    tokio::spawn(async move {
        loop {
            let res: anyhow::Result<()> = async {
                select! {
                    say_msg = say_command_subscriber.recv_async() => {
                        let say_msg = say_msg.map_err(HopperError::ZenohError)?;
                        let say_msg: String = say_msg.payload().try_to_string()?.into_owned();
                        info!("Received speech say command {}", say_msg);
                        speech_service.say_eleven_with_default_voice(&say_msg).await?;
                    }
                    say_astromech_msg = say_astromech_command_subscriber.recv_async() => {
                        let say_astromech_msg = say_astromech_msg.map_err(HopperError::ZenohError)?;
                        let say_astromech_msg: String = say_astromech_msg.payload().try_to_string()?.into_owned();
                        info!("Received speech say astromech command {}", say_astromech_msg);
                        speech_service.say_astromech(&say_astromech_msg).await?;
                    }
                    random_astromech_msg = random_astromech_command.recv_async() => {
                        let random_astromech_msg = random_astromech_msg.map_err(HopperError::ZenohError)?;
                        let count = if let Ok(random_astromech_msg) = random_astromech_msg.payload().try_to_string() {
                            random_astromech_msg.parse::<u32>().unwrap_or(20)
                        } else {
                            20
                        };
                        info!("Received play random astromech command");
                        speech_service.random_astromech_noise(count).await?;
                    }
                    play_sound_msg = play_sound_command_subscriber.recv_async() => {
                        let play_sound_msg = play_sound_msg.map_err(HopperError::ZenohError)?;
                        let play_sound_msg: String = play_sound_msg.payload().try_to_string()?.into_owned();
                        info!("Received speech play sound command {}", play_sound_msg);
                        speech_service.play_sound(&play_sound_msg).await?;
                    }
                    _random_sound_msg = random_sound_subscriber.recv_async() => {
                        info!("Received play random sound command");
                        speech_service.play_random_sound().await?;
                    }
                }
                Ok(())
            }
            .await;
            if let Err(e) = res {
                error!("Error in speech controller: {}", e);
            }
        }
    });
    Ok(())
}
