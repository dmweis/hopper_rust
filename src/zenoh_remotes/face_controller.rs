use crate::error::{HopperError, HopperResult};
use crate::face::driver::{PURPLE, RGB};
use crate::face::FaceController;
use crate::zenoh_remotes::topic_consts::{
    FACE_ANIMATION_SUBSCRIBER, FACE_COLOR_SUBSCRIBER, FACE_RANDOM_SUBSCRIBER,
};
use rand::seq::IndexedRandom;
use rand::RngExt;
use std::sync::Arc;
use tokio::select;
use tracing::*;
use zenoh::Session;

pub(crate) const RESET_FACE_COMMAND: &str = "default";
const DEFAULT_ANIMATION: &str = "larson_scanner";
const DEFAULT_COLOR: RGB = PURPLE;

pub async fn start_face_controller(
    face_controller: Arc<FaceController>,
    zenoh_session: Arc<Session>,
) -> anyhow::Result<()> {
    set_animation(&face_controller, DEFAULT_ANIMATION, DEFAULT_COLOR)?;

    let face_color_subscriber = zenoh_session
        .declare_subscriber(FACE_COLOR_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let face_animation_subscriber = zenoh_session
        .declare_subscriber(FACE_ANIMATION_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    let random_face_animation_subscriber = zenoh_session
        .declare_subscriber(FACE_RANDOM_SUBSCRIBER)
        .await
        .map_err(HopperError::ZenohError)?;

    tokio::spawn(async move {
        let mut selected_color = DEFAULT_COLOR;
        let mut selected_animation = DEFAULT_ANIMATION.to_owned();

        loop {
            let res: anyhow::Result<()> = async {
                select! {
                    color = face_color_subscriber.recv_async() => {
                        let color = color.map_err(HopperError::ZenohError)?;
                        let color: String = color.payload().try_to_string()?.into_owned();
                        info!("Received face color command {}", color);
                        match color.to_lowercase().as_str() {
                            "red" => selected_color = crate::face::driver::RED,
                            "green" => selected_color = crate::face::driver::GREEN,
                            "blue" => selected_color = crate::face::driver::BLUE,
                            "yellow" => selected_color = crate::face::driver::YELLOW,
                            "purple" => selected_color = crate::face::driver::PURPLE,
                            "cyan" => selected_color = crate::face::driver::CYAN,
                            "off" => selected_color = crate::face::driver::OFF,
                            _ => error!("Unknown color {}", color),
                        }
                        set_animation(&face_controller, &selected_animation, selected_color)?;
                    }
                    animation = face_animation_subscriber.recv_async() => {
                        let animation = animation.map_err(HopperError::ZenohError)?;
                        let animation: String = animation.payload().try_to_string()?.into_owned();
                        info!("Received face animation command {}", animation);
                        if animation.eq_ignore_ascii_case(RESET_FACE_COMMAND) {
                            selected_color = DEFAULT_COLOR;
                            selected_animation = DEFAULT_ANIMATION.to_owned();
                        } else {
                            selected_animation = animation;
                        }
                        set_animation(&face_controller, &selected_animation, selected_color)?;
                    }
                    _ = random_face_animation_subscriber.recv_async() => {
                        info!("Received random face animation command");
                        random_face(&face_controller)?;
                    }
                }
                Ok(())
            }
            .await;
            if let Err(e) = res {
                error!("Error in face controller: {}", e);
            }
        }
    });
    Ok(())
}

fn set_animation(
    face_controller: &FaceController,
    animation: &str,
    color: RGB,
) -> anyhow::Result<()> {
    match animation.to_lowercase().as_str() {
        "larson_scanner" => face_controller.larson_scanner(color)?,
        "run_animation" => face_controller.run_animation(color)?,
        "off" => face_controller.off()?,
        "cycle_all_colors" => face_controller.cycle_all_colors()?,
        "cycle_bright_colors" => face_controller.cycle_bright_colors()?,
        "cycle_normal_colors" => face_controller.cycle_normal_colors()?,
        "count_down_basic" => face_controller.count_down_basic()?,
        "breathing" => face_controller.breathing(color)?,
        "solid_color" => face_controller.solid_color(color)?,
        "speaking" => face_controller.speaking(color)?,
        _ => error!("Unknown animation {}", animation),
    }
    Ok(())
}

fn random_face(face_controller: &Arc<FaceController>) -> HopperResult<()> {
    let mut rng = rand::rng();
    let random_color = crate::face::driver::ALL_COLORS.choose(&mut rng).unwrap();

    let choice: u8 = rng.random_range(0..8);

    match choice {
        0 => face_controller.larson_scanner(*random_color)?,
        1 => face_controller.run_animation(*random_color)?,
        2 => face_controller.cycle_all_colors()?,
        3 => face_controller.cycle_bright_colors()?,
        4 => face_controller.cycle_normal_colors()?,
        5 => face_controller.count_down_basic()?,
        6 => face_controller.breathing(*random_color)?,
        7 => face_controller.solid_color(*random_color)?,
        _ => unreachable!(),
    }

    Ok(())
}
