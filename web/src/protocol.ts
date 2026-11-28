// Messages between the browser and the hopper binary.
// Mirrors src/web/protocol.rs, keep the two in sync.

export type BodyState = "standing" | "grounded" | "folded";
export type GaitId = string;
export type GaitEngine = "original" | "phase" | "phoenix";
export type Driver = "idle" | "web" | "gamepad" | "navigation";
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
    navigation: NavigationStatus;
    compliance_slope: number;
    motor_speed: number;
  };
  motion: {
    body_state: BodyState;
    navigation_ready: boolean;
    voltage: number | null;
    loop_rate_hz: number | null;
  };
  /** null when the robot has no lidar */
  lidar_active: boolean | null;
  /** null when the robot has no lidar */
  high_fives_active: boolean | null;
  /** null when Hopper was built without face tracking or it failed to start */
  face_tracking_active: boolean | null;
  /** null when the mapping client is turned off in Hopper's settings */
  mapping: MappingServiceStatus | null;
  /** Latest requested state, or null when the Wakeword control is unavailable */
  wake_word_listening: boolean | null;
}

// Mapping service, see the hopper-lidar-mapping README for the full API

export type MappingMode = "idle" | "mapping" | "localization";
export type TrackingState = "idle" | "waiting_for_scans" | "acquiring" | "tracking" | "lost";

export interface MapPoint {
  x_m: number;
  y_m: number;
}

export interface NavigationMap {
  service_instance_id: string;
  tracker_generation: number;
  map_id: string;
}

export interface NavigationTarget extends MapPoint, NavigationMap {
  attempt_id: number;
}

export type NavigationPhase =
  | "idle" | "planning" | "walking" | "waiting_for_clearance" | "arrived" | "blocked" | "stalled"
  | "stopped" | "tracking_unavailable" | "robot_busy" | "goal_out_of_range"
  | "no_path" | "goal_blocked" | "goal_outside_map" | "planner_unavailable";

/** Path from the mapping service's planner, in the map frame */
export interface NavigationPlan {
  path: MapPoint[];
  /** where the path ends, moved to the nearest reachable free cell when goal_adjusted */
  goal: MapPoint;
  goal_adjusted: boolean;
  length_m: number;
}

export interface NavigationStatus {
  phase: NavigationPhase;
  target: NavigationTarget | null;
  /** latest plan of the current or last run */
  plan: NavigationPlan | null;
}

export interface MappingStatus {
  service_instance_id: string;
  tracker_generation: number;
  mode: MappingMode;
  map_id: string | null;
  unsaved_changes: boolean;
  tracking: TrackingState;
  scan_age_ms: number | null;
  pose_age_ms: number | null;
  pose_stale: boolean;
  last_scan_status: "initialized" | "accepted" | "rejected" | null;
  last_quality: MatchQuality | null;
  consecutive_rejections: number;
  map_points: number;
  map_at_capacity: boolean;
  scan_drops: number;
  invalid_scans: number;
  /** null when not recording */
  recording: ActiveRecording | null;
  last_recording_stop: { recording_id: string; reason: "requested" | "size_limit" | "write_error" } | null;
}

export interface ActiveRecording {
  recording_id: string;
  duration_ms: number;
  scans: number;
  poses: number;
  bytes: number;
  dropped_scans: number;
}

/** From Hopper's HTTP API, GET /api/recordings */
export interface RecordingSummary {
  recording_id: string;
  bytes: number;
  /** null without a poses sidecar */
  poses_bytes: number | null;
  modified_unix_ms: number;
  active: boolean;
}

export interface MatchQuality {
  scan_points: number;
  inliers: number;
  overlap: number;
  rmse_m: number | null;
  iterations: number;
}

export interface MappingServiceStatus {
  online: boolean;
  /** null until the service sends its first status */
  status: MappingStatus | null;
}

/** LiDAR pose in the map frame */
export interface MapPose {
  x_m: number;
  y_m: number;
  yaw_rad: number;
}

export interface MappingPose {
  service_instance_id: string;
  navigation?: { clearance_mm: number[] };
  tracker_generation: number;
  mode: MappingMode;
  map_id: string | null;
  pose_stale: boolean;
  status: "initialized" | "accepted" | "rejected";
  /** null until the first match. A rejected scan repeats the last accepted pose. */
  pose: MapPose | null;
  rejection: string | null;
}

export interface MapSummary {
  map_id: string;
  point_count: number;
}

export interface MappingError {
  code: string;
  message: string;
}

export type MappingCommand =
  | { op: "start_mapping"; discard_unsaved?: boolean }
  | { op: "save_map"; map_id: string }
  /** searches the whole map without initial_pose */
  | { op: "localize"; map_id: string; initial_pose?: MapPose; discard_unsaved?: boolean }
  | { op: "idle"; discard_unsaved?: boolean }
  | { op: "delete_map"; map_id: string };

export type ServerMessage =
  | Hello
  | Status
  | { type: "error"; message: string }
  | { type: "mapping_pose"; pose: MappingPose }
  | { type: "mapping_maps"; maps: MapSummary[] }
  /** points are x0, y0, x1, y1, ... in meters. map_id is null for the map in use. */
  | { type: "mapping_map"; map_id: string | null; request_id?: number; points: number[] }
  | { type: "mapping_reply"; op: MappingCommand["op"] | "list_maps" | "get_map"; error: MappingError | null };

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
  | { type: "face_default" }
  | { type: "say"; text: string }
  | { type: "random_astromech" }
  | { type: "random_sound" }
  /** turning the LiDAR off also stops high fives */
  | { type: "set_lidar"; active: boolean }
  /** turning high fives on also turns the LiDAR on */
  | { type: "set_high_fives"; active: boolean }
  /** while it's on Hopper turns to look at faces */
  | { type: "set_face_tracking"; active: boolean }
  | { type: "set_wake_word_listening"; listening: boolean }
  | { type: "mapping"; command: MappingCommand }
  | { type: "mapping_list_maps" }
  /** map_id left out for the map in use */
  | { type: "mapping_get_map"; map_id?: string; request_id?: number }
  | { type: "navigation_start"; target: NavigationTarget }
  | { type: "navigation_keepalive" }
  | { type: "navigation_release" };
