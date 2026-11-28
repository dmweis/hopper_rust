// Messages between the browser and the hopper binary.
// Mirrors src/web/protocol.rs, keep the two in sync.

export type BodyState = "standing" | "grounded" | "folded";
export type GaitId = string;
export type GaitEngine = "original" | "phase" | "phoenix";
export type Driver = "idle" | "web" | "gamepad";
/** Dance moves are opaque, send back the id from Hello as is */
export type DanceId = unknown;

/** Phoenix's GaitLegNr: gait step at which each leg lifts, 1 to steps_in_gait */
export interface LegNumbers {
  left_front: number;
  right_front: number;
  left_middle: number;
  right_middle: number;
  left_rear: number;
  right_rear: number;
}

/** A Phoenix PHOENIXGAIT table entry, see PhoenixGaitTable in src/motion_controller/phoenix.rs */
export interface PhoenixGaitTable {
  /** informational only */
  nominal_speed_ms: number;
  steps_in_gait: number;
  nr_lifted_positions: number;
  front_down_position: number;
  lift_div_factor: number;
  tl_div_factor: number;
  half_lift_height: number;
  leg_numbers: LegNumbers;
}

export type PhoenixGaitTables = Record<GaitId, PhoenixGaitTable>;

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
  // Advanced, see GaitConfig in src/motion_controller/gait.rs
  lift_boost: number;
  max_balance_shift_m: number;
  balance_shift_speed_mps: number;
  balance_lookahead: number;
  max_balance_lookahead_s: number;
  balance_shift_penalty: number;
  direction_deceleration_m: number;
  rotation_deceleration_deg: number;
  phoenix_balance_center_height_m: number;
  phoenix_home_position_limit_m: number;
  phoenix_home_rotation_limit_deg: number;
  phoenix_balance_delay: boolean;
  /** Sending replaces only the gaits listed. The robot rejects tables that don't walk properly. */
  phoenix_gait_tables: PhoenixGaitTables;
  non_walk_step_height_m: number;
  body_translation_step_m: number;
  body_rotation_step_deg: number;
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
  lift_boost: Range;
  max_balance_shift_m: Range;
  balance_shift_speed_mps: Range;
  balance_lookahead: Range;
  max_balance_lookahead_s: Range;
  balance_shift_penalty: Range;
  direction_deceleration_m: Range;
  rotation_deceleration_deg: Range;
  phoenix_balance_center_height_m: Range;
  phoenix_home_position_limit_m: Range;
  phoenix_home_rotation_limit_deg: Range;
  non_walk_step_height_m: Range;
  body_translation_step_m: Range;
  body_rotation_step_deg: Range;
}

export interface Hello {
  type: "hello";
  gaits: { id: GaitId; name: string; engine: GaitEngine }[];
  dances: { id: DanceId; name: string }[];
  face_colors: string[];
  face_animations: string[];
  limits: Limits;
  /** Phoenix's own tables, for resetting edited ones */
  phoenix_default_tables: PhoenixGaitTables;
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
