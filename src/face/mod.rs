pub mod animations;
pub mod driver;

use crate::imu::{ImuReading, ImuSerialReader};
use animations::Animation;
use driver::Result;
pub use driver::{ColorPacket, LedControllerError, LedDriver, RGB};
use std::{
    sync::{
        mpsc::{self, sync_channel, SyncSender},
        Mutex,
    },
    thread::{spawn, JoinHandle},
};
use tokio::sync::watch;
use tracing::*;

enum ColorCommand {
    Animation(Animation),
    TemporaryAnimation(Animation),
    ClearTemporaryAnimation,
    Exit,
}

pub struct FaceController {
    sender: SyncSender<ColorCommand>,
    thread_handle: Option<JoinHandle<()>>,
    last_animation: Mutex<Option<Animation>>,
}

impl FaceController {
    pub fn open(port_name: &str) -> Result<Self> {
        Ok(Self::start(LedDriver::open(port_name)?, None))
    }

    pub fn open_with_imu(port_name: &str) -> Result<(Self, watch::Receiver<Option<ImuReading>>)> {
        Self::start_with_imu(LedDriver::open(port_name)?)
    }

    fn start_with_imu(driver: LedDriver) -> Result<(Self, watch::Receiver<Option<ImuReading>>)> {
        let (sender, readings) = watch::channel(None);
        let imu_reader = ImuSerialReader::spawn(driver.imu_read_port()?, sender);
        Ok((Self::start(driver, Some(imu_reader)), readings))
    }

    fn start(mut driver: LedDriver, imu_reader: Option<ImuSerialReader>) -> Self {
        let (sender, rx) = sync_channel(5);

        let join_handle = spawn(move || {
            let _imu_reader = imu_reader;
            let mut permanent_animation = Animation::Off;
            let mut animation = permanent_animation.clone();
            let mut iterator = animation.to_iterator();
            #[allow(clippy::while_let_loop)]
            loop {
                if let Ok(optional_message) = rx.try_recv_optional() {
                    if let Some(message) = optional_message {
                        match message {
                            ColorCommand::Animation(new_animation) => {
                                permanent_animation = new_animation.clone();
                                animation = new_animation;
                                iterator = animation.to_iterator();
                            }
                            ColorCommand::TemporaryAnimation(new_animation) => {
                                animation = new_animation;
                                iterator = animation.to_iterator();
                            }
                            ColorCommand::ClearTemporaryAnimation => {
                                animation = permanent_animation.clone();
                                iterator = animation.to_iterator();
                            }
                            ColorCommand::Exit => break,
                        }
                    }
                } else {
                    break;
                }
                if let Some(packet) = iterator.next() {
                    if driver.send(&packet).is_err() {
                        error!("Failed to send message to face controller");
                        break;
                    }
                } else {
                    iterator = animation.to_iterator();
                }
            }
        });
        FaceController {
            sender,
            thread_handle: Some(join_handle),
            last_animation: Mutex::new(None),
        }
    }

    pub fn larson_scanner(&self, color: RGB) -> Result<()> {
        self.set_animation(Animation::LarsonScanner(color))
    }

    pub fn run_animation(&self, color: RGB) -> Result<()> {
        self.set_animation(Animation::RunAnimation(color))
    }

    pub fn cycle_all_colors(&self) -> Result<()> {
        self.set_animation(Animation::CycleAllColors)
    }

    pub fn cycle_bright_colors(&self) -> Result<()> {
        self.set_animation(Animation::CycleBrightColors)
    }

    pub fn cycle_normal_colors(&self) -> Result<()> {
        self.set_animation(Animation::CycleNormalColors)
    }

    pub fn count_down_basic(&self) -> Result<()> {
        self.set_animation(Animation::CountDownBasic)
    }

    pub fn count_down(&self, colors: Vec<RGB>) -> Result<()> {
        self.set_animation(Animation::CountDown(colors))
    }

    pub fn breathing(&self, color: RGB) -> Result<()> {
        self.set_animation(Animation::Breathing(color))
    }

    pub fn solid_color(&self, color: RGB) -> Result<()> {
        self.set_animation(Animation::SolidColor(color))
    }

    pub fn speaking(&self, color: RGB) -> Result<()> {
        self.set_animation(Animation::SpeakingRandom(color))
    }

    pub fn off(&self) -> Result<()> {
        self.set_animation(Animation::Off)
    }

    pub fn set_animation(&self, animation: Animation) -> Result<()> {
        {
            let mut last_animation = self.last_animation.lock().unwrap();
            *last_animation = Some(animation.clone());
        }
        self.sender
            .send(ColorCommand::Animation(animation))
            .map_err(|_| LedControllerError::CommThreadError)?;
        Ok(())
    }

    pub fn set_temporary_animation(&self, animation: Animation) -> Result<()> {
        {
            let mut last_animation = self.last_animation.lock().unwrap();
            *last_animation = Some(animation.clone());
        }
        self.sender
            .send(ColorCommand::TemporaryAnimation(animation))
            .map_err(|_| LedControllerError::CommThreadError)?;
        Ok(())
    }

    pub fn clear_temporary_animation(&self) -> Result<()> {
        self.sender
            .send(ColorCommand::ClearTemporaryAnimation)
            .map_err(|_| LedControllerError::CommThreadError)?;
        Ok(())
    }

    pub fn get_last_animation(&self) -> Option<Animation> {
        let last_animation = self.last_animation.lock().unwrap();
        last_animation.clone()
    }
}

impl Drop for FaceController {
    fn drop(&mut self) {
        let _ = self.sender.send(ColorCommand::Exit);
        if let Some(handle) = self.thread_handle.take() {
            let _ = handle.join();
        }
    }
}

pub trait MpscChannelHelper<T> {
    fn try_recv_optional(&self) -> std::result::Result<Option<T>, mpsc::TryRecvError>;
}

impl<T> MpscChannelHelper<T> for mpsc::Receiver<T> {
    fn try_recv_optional(&self) -> std::result::Result<Option<T>, mpsc::TryRecvError> {
        match self.try_recv() {
            Ok(value) => Ok(Some(value)),
            Err(error) => match error {
                mpsc::TryRecvError::Empty => Ok(None),
                mpsc::TryRecvError::Disconnected => Err(error),
            },
        }
    }
}
