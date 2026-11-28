// Messages between the browser and the hopper binary.
// Mirrors src/web/protocol.rs, keep the two in sync.

export type BodyState = "standing" | "grounded" | "folded";
export type GaitId = string;
export type GaitEngine = "original" | "phase" | "phoenix";
export type Driver = "idle" | "web" | "gamepad";
/** Dance moves are opaque, send back the id from Hello as is */
export type DanceId = unknown;

export interface WalkingConfig {
  max_step_distance_m: number;
  step_time_ms: number;
  step_height_m: number;
  max_yaw_rate_deg: number;
  aggressive_leg_lift: boolean;
  gait: GaitId;
  balance: boolean;
  balance_strength: number;
  swing_scale: number;
  vertical_lift: number;
}

export interface Range {
  min: number;
  max: number;
  step: number;
}

export interface Limits {
  max_step_distance_m: Range;
  step_time_ms: Range;
  step_height_m: Range;
  max_yaw_rate_deg: Range;
  balance_strength: Range;
  swing_scale: Range;
  vertical_lift: Range;
  height_offset_m: Range;
  compliance_slope: Range;
  motor_speed: Range;
}

export interface Hello {
  type: "hello";
  gaits: { id: GaitId; name: string; engine: GaitEngine }[];
  dances: { id: DanceId; name: string }[];
  face_colors: string[];
  face_animations: string[];
  limits: Limits;
  drive_repeat_ms: number;
}

export interface Status {
  type: "status";
  control: {
    walking: WalkingConfig;
    fast_walking: boolean;
    height_offset_m: number;
    driver: Driver;
    compliance_slope: number;
    motor_speed: number;
  };
  motion: {
    body_state: BodyState;
    voltage: number | null;
    loop_rate_hz: number | null;
  };
  /** null when the robot has no lidar */
  lidar_active: boolean | null;
}

export type ServerMessage = Hello | Status | { type: "error"; message: string };

/** All stick values are -1 to 1 */
export type ClientMessage =
  /** x forward, y left, yaw turning left */
  | { type: "drive"; x: number; y: number; yaw: number }
  /** x forward, y left, z up, roll right, pitch nose up, yaw */
  | { type: "pose"; x: number; y: number; z: number; roll: number; pitch: number; yaw: number }
  | { type: "stop" }
  | { type: "body_state"; state: BodyState }
  | ({ type: "walking_config" } & Partial<WalkingConfig>)
  | { type: "speed_mode"; fast: boolean }
  | { type: "height_offset"; meters: number }
  | { type: "dance"; dance: DanceId }
  | { type: "compliance_slope"; value: number }
  | { type: "motor_speed"; value: number }
  /** everything on the settings page back to what the robot starts with */
  | { type: "reset_settings" }
  | { type: "face_color"; color: string }
  | { type: "face_animation"; animation: string }
  | { type: "face_random" }
  | { type: "say"; text: string }
  | { type: "random_astromech" }
  | { type: "random_sound" }
  | { type: "set_lidar"; active: boolean };
