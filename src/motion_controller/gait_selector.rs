//! Runs whichever gait engine the selected gait needs
//!
//! Phase based gaits run on [`GaitEngine`], Phoenix gaits on [`PhoenixGaitEngine`].
//! The original tripod runs on neither, the motion controller handles it.
//! Switching gait while walking first brings the robot to a stop on the current engine.

use super::gait::{GaitConfig, GaitEngine, GaitType};
use super::phoenix::PhoenixGaitEngine;
use super::walking::MoveCommand;
use crate::ik_controller::leg_positions::LegPositions;
use nalgebra::Vector2;

pub struct GaitSelector {
    gait: GaitType,
    pending_gait: Option<GaitType>,
    phase: GaitEngine,
    phoenix: PhoenixGaitEngine,
}

impl GaitSelector {
    pub fn new(gait: GaitType) -> Self {
        Self {
            gait,
            pending_gait: None,
            phase: GaitEngine::new(gait),
            phoenix: PhoenixGaitEngine::new(gait),
        }
    }

    /// Currently executing gait
    pub fn gait(&self) -> GaitType {
        self.gait
    }

    /// Gait that will be executing once any pending switch is done
    pub fn requested_gait(&self) -> GaitType {
        self.pending_gait.unwrap_or(self.gait)
    }

    /// Switch gait, stopping first if walking
    pub fn request_gait(&mut self, gait: GaitType) {
        if !self.is_active() {
            self.switch_to(gait);
        } else if gait == self.gait {
            self.pending_gait = None;
        } else {
            self.pending_gait = Some(gait);
        }
    }

    fn switch_to(&mut self, gait: GaitType) {
        self.gait = gait;
        self.pending_gait = None;
        self.phase.request_gait(gait);
        self.phoenix.request_gait(gait);
    }

    pub fn is_active(&self) -> bool {
        self.phase.is_active() || self.phoenix.is_active()
    }

    /// Feet on the ground of the engine running the current gait, in [`LegPositions::as_legs`] order
    pub fn grounded_legs(&self) -> [bool; 6] {
        if self.gait.is_phoenix() {
            self.phoenix.lifted_legs().map(|lifted| !lifted)
        } else {
            self.phase.grounded_legs()
        }
    }

    pub fn set_config(&mut self, config: GaitConfig) {
        self.phase.set_config(config);
        self.phoenix.set_config(config);
    }

    pub fn start(&mut self, pose: &LegPositions) {
        if self.gait.is_phoenix() {
            self.phoenix.start(pose);
        } else {
            self.phase.start(pose);
        }
    }

    /// Last written positions of the engine running the current gait
    pub fn positions(&self) -> LegPositions {
        if self.gait.is_phoenix() {
            self.phoenix.positions()
        } else {
            self.phase.positions()
        }
    }

    pub fn tick(&mut self, dt: f32, neutral: &LegPositions, command: &MoveCommand) -> LegPositions {
        // stop before switching
        let command = if self.pending_gait.is_some() {
            MoveCommand::with_optional_fields(
                Vector2::zeros(),
                0.0,
                command.step_time(),
                command.step_height(),
                command.aggressive_leg_lift(),
            )
        } else {
            *command
        };
        let pose = if self.gait.is_phoenix() {
            self.phoenix.tick(dt, neutral, &command)
        } else {
            self.phase.tick(dt, neutral, &command)
        };
        if !self.is_active() {
            if let Some(gait) = self.pending_gait {
                self.switch_to(gait);
            }
        }
        pose
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::motion_controller::stance::relaxed_stance;
    use std::time::Duration;

    fn walk() -> MoveCommand {
        MoveCommand::with_optional_fields(
            Vector2::new(0.02, 0.0),
            0.0,
            Duration::from_millis(400),
            0.03,
            false,
        )
    }

    #[test]
    fn idle_switch_is_immediate() {
        let mut selector = GaitSelector::new(GaitType::Ripple);
        selector.request_gait(GaitType::PhoenixRipple12);
        assert_eq!(selector.gait(), GaitType::PhoenixRipple12);
    }

    #[test]
    fn switching_engines_waits_for_stop() {
        let neutral = relaxed_stance();
        for (from, to) in [
            (GaitType::Ripple, GaitType::PhoenixRipple12),
            (GaitType::PhoenixWave24, GaitType::Wave),
            (GaitType::PhoenixTripod8, GaitType::OriginalTripod),
        ] {
            let mut selector = GaitSelector::new(from);
            selector.start(neutral);
            for _ in 0..100 {
                selector.tick(0.02, neutral, &walk());
            }
            assert!(selector.is_active());
            selector.request_gait(to);
            assert_eq!(selector.gait(), from);
            let mut ticks = 0;
            let mut previous = selector.positions();
            while selector.is_active() {
                let pose = selector.tick(0.02, neutral, &walk());
                for (now, before) in pose.as_legs().iter().zip(previous.as_legs()) {
                    assert!((**now - *before).norm() < 0.02, "{from:?} jumped");
                }
                previous = pose;
                ticks += 1;
                assert!(ticks < 1000, "{from:?} never stopped");
            }
            assert_eq!(selector.gait(), to);
            for (foot, neutral_foot) in previous.as_legs().iter().zip(neutral.as_legs()) {
                assert!(
                    (**foot - *neutral_foot).norm() < 0.004,
                    "{from:?} stopped away from neutral"
                );
            }
        }
    }
}
