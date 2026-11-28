// Pretend to be Hopper for working on the web interface without the robot.
//
//   npm run mock   (WebSocket on :8090)
//   npm run dev    (Vite proxies /ws to the mock)
//
// Logs every message the browser sends. Implements the dead man's switch
// like the robot so the timeout can be tried out.
import http from "node:http";
import { WebSocketServer } from "ws";

const PORT = Number(process.env.PORT ?? 8090);
const DRIVE_TIMEOUT_MS = 400;

const range = (min, max, step) => ({ min, max, step });
const gaits = [
  ["original_tripod", "original tripod", "original"],
  ["tripod", "tripod", "phase"],
  ["staggered_tripod", "staggered tripod", "phase"],
  ["tetrapod", "tetrapod", "phase"],
  ["ripple", "ripple", "phase"],
  ["wave", "wave", "phase"],
  ["phoenix_tripod8", "phoenix tripod 8", "phoenix"],
  ["phoenix_tripod6", "phoenix tripod 6", "phoenix"],
  ["phoenix_tripple12", "phoenix tripple 12", "phoenix"],
  ["phoenix_tripple16", "phoenix tripple 16", "phoenix"],
  ["phoenix_ripple12", "phoenix ripple 12", "phoenix"],
  ["phoenix_wave24", "phoenix wave 24", "phoenix"],
].map(([id, name, engine]) => ({ id, name, engine }));

// Phoenix order RR, RM, RF, LR, LM, LF like the APG table in Phoenix_Code.h
const phoenixTable = (nominal_speed_ms, steps_in_gait, nr_lifted_positions, front_down_position, lift_div_factor, tl_div_factor, half_lift_height, [rr, rm, rf, lr, lm, lf]) => ({
  nominal_speed_ms, steps_in_gait, nr_lifted_positions, front_down_position, lift_div_factor, tl_div_factor, half_lift_height,
  leg_numbers: { left_front: lf, right_front: rf, left_middle: lm, right_middle: rm, left_rear: lr, right_rear: rr },
});
const phoenixDefaultTables = {
  phoenix_tripod8: phoenixTable(70, 8, 3, 2, 2, 4, 3, [1, 5, 1, 5, 1, 5]),
  phoenix_tripod6: phoenixTable(50, 6, 2, 1, 2, 4, 1, [1, 4, 1, 4, 1, 4]),
  phoenix_tripple12: phoenixTable(50, 12, 3, 2, 2, 8, 3, [5, 10, 3, 11, 4, 9]),
  phoenix_tripple16: phoenixTable(50, 16, 5, 3, 4, 10, 1, [6, 13, 4, 14, 5, 12]),
  phoenix_ripple12: phoenixTable(70, 12, 3, 2, 2, 8, 3, [7, 11, 3, 1, 5, 9]),
  phoenix_wave24: phoenixTable(70, 24, 3, 2, 2, 20, 3, [13, 17, 21, 1, 5, 9]),
};

/** Only the simple checks, the robot also simulates the gait */
function tableError(gait, table) {
  if (!(gait in phoenixDefaultTables)) return `${gait} is not a Phoenix style gait and has no gait table`;
  const steps = table.steps_in_gait;
  if (!(table.tl_div_factor >= 1 && table.tl_div_factor < steps))
    return `Rejected ${gait} gait table: tl_div_factor must be at least 1 and less than steps_in_gait (${steps}), got ${table.tl_div_factor}`;
  if (![1, 2, 3, 5].includes(table.nr_lifted_positions))
    return `Rejected ${gait} gait table: nr_lifted_positions must be 1, 2, 3 or 5, got ${table.nr_lifted_positions}`;
  for (const [leg, number] of Object.entries(table.leg_numbers))
    if (!(number >= 1 && number <= steps)) return `Rejected ${gait} gait table: ${leg.replace("_", " ")} leg number must be 1 to steps_in_gait (${steps}), got ${number}`;
  return null;
}

const hello = {
  type: "hello",
  gaits,
  dances: [
    ["happy_dance", "Happy dance"],
    ["wave_hi", "Wave"],
    ["wave_hi_with_sound", "Wave + sound"],
    ["roar", "Roar"],
    ["sad_emote", "Sad"],
    ["combat_cry", "Combat cry"],
    ["panic_squirm", "Panic"],
    [{ lift_leg: { leg: "left_front", time: 4 } }, "Lift leg"],
    ["random", "Random"],
  ].map(([id, name]) => ({ id, name })),
  face_colors: ["red", "green", "blue", "yellow", "purple", "cyan", "off"],
  face_animations: ["larson_scanner", "run_animation", "breathing", "solid_color", "speaking", "cycle_all_colors", "cycle_bright_colors", "cycle_normal_colors", "count_down_basic", "off"],
  limits: {
    max_step_distance_m: range(0.005, 0.05, 0.001),
    step_time_ms: range(100, 1000, 10),
    step_height_m: range(0.01, 0.06, 0.001),
    max_yaw_rate_deg: range(5, 45, 1),
    balance_strength: range(0, 1, 0.05),
    swing_scale: range(0.5, 1, 0.05),
    vertical_lift: range(0, 0.3, 0.01),
    height_offset_m: range(-0.03, 0.05, 0.005),
    compliance_slope: range(2, 254, 1),
    motor_speed: range(1, 1023, 1),
    lift_boost: range(1, 3, 0.1),
    max_balance_shift_m: range(0, 0.035, 0.001),
    balance_shift_speed_mps: range(0.05, 0.3, 0.01),
    balance_lookahead: range(0, 0.5, 0.01),
    max_balance_lookahead_s: range(0.1, 0.5, 0.01),
    balance_shift_penalty: range(0, 0.2, 0.01),
    direction_deceleration_m: range(0.02, 0.2, 0.005),
    rotation_deceleration_deg: range(10, 120, 5),
    phoenix_balance_center_height_m: range(0.05, 0.3, 0.005),
    phoenix_home_position_limit_m: range(0.001, 0.005, 0.0005),
    phoenix_home_rotation_limit_deg: range(1, 5, 0.5),
    non_walk_step_height_m: range(0.01, 0.05, 0.001),
    body_translation_step_m: range(0.001, 0.008, 0.0005),
    body_rotation_step_deg: range(0.25, 3, 0.25),
  },
  phoenix_default_tables: phoenixDefaultTables,
  drive_repeat_ms: DRIVE_TIMEOUT_MS / 5,
};

const state = {
  control: {
    walking: {
      max_step_distance_m: 0.025, step_time_ms: 360, step_height_m: 0.03, max_yaw_rate_deg: 15,
      aggressive_leg_lift: false, gait: "original_tripod", balance: false, balance_strength: 1,
      swing_scale: 1, vertical_lift: 0, lift_boost: 1,
      max_balance_shift_m: 0.025, balance_shift_speed_mps: 0.15, balance_lookahead: 0.25, max_balance_lookahead_s: 0.3,
      balance_shift_penalty: 0.05, direction_deceleration_m: 0.1, rotation_deceleration_deg: 60,
      phoenix_balance_center_height_m: 0.15, phoenix_home_position_limit_m: 0.002, phoenix_home_rotation_limit_deg: 2,
      phoenix_balance_delay: false, phoenix_gait_tables: structuredClone(phoenixDefaultTables),
      non_walk_step_height_m: 0.03, body_translation_step_m: 0.004, body_rotation_step_deg: 1,
    },
    fast_walking: false,
    height_offset_m: 0,
    driver: "idle",
    navigation: { phase: "idle", target: null, plan: null },
    compliance_slope: 64,
    motor_speed: 1023,
  },
  motion: { body_state: "grounded", navigation_ready: false, voltage: 12.1, loop_rate_hz: 50 },
  lidar_active: false,
  high_fives_active: false,
  face_tracking_active: false,
  mapping: { online: true, status: null },
  wake_word_listening: true,
};

// Pretend mapping service: a 6 x 4 m room with a box in it.
const room = [];
for (let x = -1; x <= 5; x += 0.05) room.push([x, -1], [x, 3]);
for (let y = -1; y <= 3; y += 0.05) room.push([-1, y], [5, y]);
for (let x = 2; x <= 2.6; x += 0.05) room.push([x, 1.2], [x, 1.8]);
const rounded = (value) => Math.round(value * 1000) / 1000;
const savedMaps = new Map([["workshop", [...room]]]);
const mapper = {
  instance: "mock-mapper",
  generation: 0,
  mode: "idle",
  map_id: null,
  points: [],
  saved_points: 0,
  started: 0,
  last_pose: null,
};
const mapperStatus = () => {
  const active = mapper.mode !== "idle";
  const elapsed = Date.now() - mapper.started;
  const tracking = !active ? "idle" : !state.lidar_active ? (mapper.last_pose ? "lost" : "waiting_for_scans") : elapsed < 2000 ? "acquiring" : "tracking";
  return {
    service_instance_id: mapper.instance,
    tracker_generation: mapper.generation,
    mode: mapper.mode,
    map_id: mapper.map_id,
    unsaved_changes: mapper.mode === "mapping" && mapper.points.length !== mapper.saved_points,
    tracking,
    scan_age_ms: state.lidar_active ? 80 : null,
    pose_age_ms: tracking === "tracking" ? 80 : null,
    pose_stale: tracking !== "tracking",
    last_scan_status: tracking === "tracking" ? "accepted" : null,
    last_quality: tracking === "tracking" ? { scan_points: 220, inliers: 210, overlap: 0.95, rmse_m: 0.02, iterations: 6 } : null,
    consecutive_rejections: 0,
    map_points: mapper.mode === "localization" ? savedMaps.get(mapper.map_id)?.length ?? 0 : mapper.points.length,
    map_at_capacity: false,
    scan_drops: 0,
    invalid_scans: 0,
    recording: recorder.active
      ? {
          recording_id: recorder.active.id,
          duration_ms: Date.now() - recorder.active.started,
          scans: recorder.active.scans,
          poses: recorder.active.poses,
          bytes: 8 + recorder.active.scans * 15000,
          dropped_scans: 0,
        }
      : null,
    last_recording_stop: recorder.lastStop,
  };
};

// Pretend recordings, the HTTP API below mirrors Hopper's
const recorder = {
  active: null,
  lastStop: null,
  saved: new Map([["rec-20261128-170405", { bytes: 1_048_576, poses_bytes: 52_000, modified_unix_ms: Date.now() - 3_600_000 }]]),
};
const stamp = () => new Date().toISOString().replace(/[-:]/g, "").replace("T", "-").slice(0, 15);
const lidarNeeded = () => state.high_fives_active || mapper.mode !== "idle" || recorder.active != null;
const recordingsList = () => {
  const list = [...recorder.saved].map(([recording_id, file]) => ({ recording_id, ...file, active: false }));
  if (recorder.active)
    list.push({
      recording_id: recorder.active.id,
      bytes: 8 + recorder.active.scans * 15000,
      poses_bytes: recorder.active.poses ? recorder.active.poses * 300 : null,
      modified_unix_ms: Date.now(),
      active: true,
    });
  return list.sort((a, b) => b.modified_unix_ms - a.modified_unix_ms);
};
const apiError = (code, message) => ({ ok: false, error: { code, message } });
function handleApi(method, path, body) {
  if (method === "GET" && path === "/api/mapping/status") return [200, state.mapping];
  if (method === "GET" && path === "/api/recordings") return [200, { recordings: recordingsList() }];
  if (method === "POST" && path === "/api/recordings/start") {
    if (recorder.active) return [409, apiError("already_recording", "a recording is already running")];
    const id = body?.recording_id ?? `rec-${stamp()}`;
    if (recorder.saved.has(id)) return [409, apiError("recording_exists", "a recording with this ID already exists")];
    recorder.active = { id, started: Date.now(), scans: 0, poses: 0 };
    state.lidar_active = true;
    return [200, { ok: true, result: { recording: { recording_id: id } } }];
  }
  if (method === "POST" && path === "/api/recordings/stop") {
    if (!recorder.active) return [409, apiError("not_recording", "no recording is running")];
    const { id, scans, poses } = recorder.active;
    const summary = { bytes: 8 + scans * 15000, poses_bytes: poses ? poses * 300 : null, modified_unix_ms: Date.now() };
    recorder.saved.set(id, summary);
    recorder.active = null;
    recorder.lastStop = { recording_id: id, reason: "requested" };
    if (!lidarNeeded()) state.lidar_active = false;
    return [200, { ok: true, result: { recording: { recording_id: id, ...summary, active: false } } }];
  }
  const file = path.match(/^\/api\/recordings\/([^/]+)$/)?.[1];
  if (file && method === "DELETE") {
    if (recorder.active?.id === file) return [409, apiError("recording_in_use", "stop this recording before deleting it")];
    if (!recorder.saved.delete(file)) return [404, apiError("recording_not_found", "no recording has this ID")];
    return [200, { ok: true }];
  }
  if (file && method === "GET") {
    const [, id, kind] = file.match(/^(.+?)\.(hplidar|poses\.jsonl)$/) ?? [];
    const saved = recorder.saved.get(id);
    const size = kind === "hplidar" ? saved?.bytes : saved?.poses_bytes;
    if (size == null) return [404, apiError("recording_not_found", "no recording has this file")];
    const data = Buffer.alloc(size);
    if (kind === "hplidar") data.write("HPLIDAR\x01", "latin1");
    return [200, data];
  }
  return [404, apiError("invalid_key", "unknown API path")];
}
const updateMapping = () => {
  state.mapping.status = state.mapping.online ? mapperStatus() : null;
};
const setMappingActive = (active) => {
  if (active) state.lidar_active = true;
  else if (!lidarNeeded()) state.lidar_active = false;
};
const replace = (mode, map_id) => {
  mapper.generation += 1;
  mapper.mode = mode;
  mapper.map_id = map_id;
  mapper.points = [];
  mapper.saved_points = 0;
  mapper.started = Date.now();
  mapper.last_pose = null;
  setMappingActive(mode !== "idle");
};
const mappingCommand = (command) => {
  const unsaved = mapper.mode === "mapping" && mapper.points.length !== mapper.saved_points;
  const leaving = ["start_mapping", "localize", "idle"].includes(command.op);
  if (leaving && unsaved && !command.discard_unsaved) return { code: "unsaved_changes", message: "save the map or pass discard_unsaved: true" };
  switch (command.op) {
    case "start_mapping":
      replace("mapping", null);
      return null;
    case "save_map":
      if (mapper.mode !== "mapping") return { code: "invalid_mode", message: "save_map requires mapping mode" };
      if (mapper.points.length < 30) return { code: "map_uninitialized", message: "no initialized map to save" };
      if (savedMaps.has(command.map_id)) return { code: "map_exists", message: "a map with this ID already exists" };
      savedMaps.set(command.map_id, [...mapper.points]);
      mapper.saved_points = mapper.points.length;
      return null;
    case "localize":
      if (!savedMaps.has(command.map_id)) return { code: "map_not_found", message: "no saved map has this ID" };
      replace("localization", command.map_id);
      return null;
    case "idle":
      if (mapper.mode !== "idle") replace("idle", null);
      return null;
    case "delete_map":
      if (mapper.mode === "localization" && mapper.map_id === command.map_id) return { code: "map_in_use", message: "stop localizing against this map before deleting it" };
      if (!savedMaps.delete(command.map_id)) return { code: "map_not_found", message: "no saved map has this ID" };
      return null;
  }
  return { code: "invalid_request", message: `unknown op ${command.op}` };
};
const mapsMessage = () => ({
  type: "mapping_maps",
  maps: [...savedMaps].sort(([a], [b]) => a.localeCompare(b)).map(([map_id, points]) => ({ map_id, point_count: points.length })),
});

const { driver: _driver, navigation: _navigation, ...defaults } = structuredClone(state.control);

let lastDrive = null;
let navigationOwner = null;
let navigationHeartbeat = 0;
function finishNavigation(phase) {
  if (!navigationOwner) return;
  navigationOwner = null;
  state.control.navigation.phase = phase;
  state.control.driver = "idle";
  broadcast();
}
const clients = new Set();
const broadcast = () => {
  updateMapping();
  const message = JSON.stringify({ type: "status", ...state });
  clients.forEach((client) => client.send(message));
};

// 5 Hz scans while the pretend LiDAR runs
setInterval(() => {
  if (recorder.active && state.lidar_active) {
    recorder.active.scans += 1;
    if (mapper.mode !== "idle") recorder.active.poses += 1;
  }
  if (!state.lidar_active || mapper.mode === "idle") return;
  const t = (Date.now() - mapper.started) / 1000;
  const pose = mapper.mode === "mapping"
    ? { x_m: 2 + 1.8 * Math.cos(t / 6), y_m: 1 + 1.2 * Math.sin(t / 6), yaw_rad: t / 6 + Math.PI / 2 }
    : mapper.last_pose ?? { x_m: 1, y_m: 0, yaw_rad: 0 };
  if (navigationOwner) {
    const { x_m, y_m } = state.control.navigation.target;
    const distance = Math.hypot(x_m - pose.x_m, y_m - pose.y_m);
    if (distance <= 0.15) finishNavigation("arrived");
    else {
      pose.x_m += 0.05 * (x_m - pose.x_m) / distance;
      pose.y_m += 0.05 * (y_m - pose.y_m) / distance;
    }
  }
  const acquiring = t < 2;
  if (!acquiring) mapper.last_pose = pose;
  if (mapper.mode === "mapping") {
    // map what's within 3 m
    const seen = room.filter(([x, y]) => Math.hypot(x - pose.x_m, y - pose.y_m) < 3);
    const known = new Set(mapper.points.map(([x, y]) => `${x},${y}`));
    for (const point of seen) if (!known.has(`${point[0]},${point[1]}`)) mapper.points.push(point);
  }
  const message = JSON.stringify({
    type: "mapping_pose",
    pose: {
      service_instance_id: mapper.instance,
      tracker_generation: mapper.generation,
      mode: mapper.mode,
      map_id: mapper.map_id,
      pose_stale: acquiring,
      status: acquiring ? "rejected" : "accepted",
      pose: mapper.last_pose,
      rejection: acquiring ? "global_ambiguous" : null,
      navigation: !acquiring && mapper.mode === "localization" ? { clearance_mm: Array(24).fill(500) } : undefined,
    },
  });
  clients.forEach((client) => client.send(message));
}, 200);

setInterval(() => {
  if (navigationOwner && Date.now() - navigationHeartbeat > 800) finishNavigation("stopped");
  if (lastDrive && Date.now() - lastDrive > DRIVE_TIMEOUT_MS) {
    console.log("dead man's switch: stopping");
    lastDrive = null;
    state.control.driver = "idle";
    broadcast();
  }
}, 50);
setInterval(broadcast, 1000);

const httpServer = http.createServer((request, response) => {
  let text = "";
  request.on("data", (chunk) => (text += chunk));
  request.on("end", () => {
    const path = new URL(request.url, "http://mock").pathname;
    console.log(request.method, path, text);
    let body;
    try {
      body = text ? JSON.parse(text) : undefined;
    } catch {
      response.writeHead(400, { "Content-Type": "application/json" }).end(JSON.stringify(apiError("invalid_request", "bad JSON")));
      return;
    }
    const [status, reply] = handleApi(request.method, path, body);
    if (Buffer.isBuffer(reply)) {
      response.writeHead(status, { "Content-Type": "application/octet-stream", "Content-Disposition": `attachment; filename="${path.split("/").pop()}"` }).end(reply);
    } else {
      response.writeHead(status, { "Content-Type": "application/json" }).end(JSON.stringify(reply));
    }
    broadcast();
  });
});
const server = new WebSocketServer({ server: httpServer, path: "/ws" });
httpServer.listen(PORT);
server.on("connection", (socket) => {
  console.log("browser connected");
  clients.add(socket);
  socket.send(JSON.stringify(hello));
  broadcast();
  socket.on("message", (data) => {
    const message = JSON.parse(String(data));
    const { type, ...body } = message;
    if (type !== "drive" && type !== "pose" && type !== "navigation_keepalive") console.log(type, body);
    switch (type) {
      case "drive":
      case "pose":
        finishNavigation("stopped");
        if (!lastDrive) console.log(type, body);
        lastDrive = Date.now();
        state.control.driver = "web";
        break;
      case "stop":
        finishNavigation("stopped");
        lastDrive = null;
        state.control.driver = "idle";
        break;
      case "body_state":
        finishNavigation("stopped");
        state.motion.body_state = body.state;
        state.motion.navigation_ready = body.state === "standing";
        break;
      case "navigation_start": {
        if (navigationOwner) break;
        const { target } = body;
        const phase = mapperStatus().tracking === "tracking" && target.map_id === mapper.map_id
          && target.tracker_generation === mapper.generation && target.service_instance_id === mapper.instance
          ? "walking" : "tracking_unavailable";
        // a straight path with a waypoint halfway, like a planner would send
        const start = mapper.last_pose ?? { x_m: 1, y_m: 0 };
        const middle = { x_m: (start.x_m + target.x_m) / 2, y_m: (start.y_m + target.y_m) / 2 };
        const path = [{ x_m: start.x_m, y_m: start.y_m }, middle, { x_m: target.x_m, y_m: target.y_m }];
        const plan = phase === "walking"
          ? { path, goal: path[2], goal_adjusted: false, length_m: Math.hypot(target.x_m - start.x_m, target.y_m - start.y_m) }
          : null;
        state.control.navigation = { phase, target, plan };
        if (phase === "walking") {
          navigationOwner = socket;
          navigationHeartbeat = Date.now();
          state.control.driver = "navigation";
        }
        break;
      }
      case "navigation_keepalive":
        if (navigationOwner === socket) navigationHeartbeat = Date.now();
        return;
      case "navigation_release":
        if (navigationOwner === socket) finishNavigation("stopped");
        break;
      case "walking_config": {
        const { phoenix_gait_tables: tables = {}, ...rest } = body;
        Object.assign(state.control.walking, rest);
        for (const [gait, table] of Object.entries(tables)) {
          const error = tableError(gait, table);
          if (error) socket.send(JSON.stringify({ type: "error", message: error }));
          else state.control.walking.phoenix_gait_tables[gait] = table;
        }
        break;
      }
      case "speed_mode":
        state.control.fast_walking = body.fast;
        Object.assign(state.control.walking, body.fast ? { max_step_distance_m: 0.03, step_time_ms: 160 } : { max_step_distance_m: 0.025, step_time_ms: 360 });
        break;
      case "height_offset":
        state.control.height_offset_m = body.meters;
        break;
      case "compliance_slope":
        state.control.compliance_slope = body.value;
        break;
      case "motor_speed":
        state.control.motor_speed = body.value;
        break;
      case "reset_settings":
        Object.assign(state.control, structuredClone(defaults));
        break;
      case "set_lidar":
        if (!body.active) finishNavigation("tracking_unavailable");
        state.lidar_active = body.active;
        if (!body.active) state.high_fives_active = false;
        break;
      case "set_high_fives":
        if (body.active) finishNavigation("robot_busy");
        state.high_fives_active = body.active;
        if (body.active) state.lidar_active = true;
        break;
      case "set_face_tracking":
        state.face_tracking_active = body.active;
        break;
      case "set_wake_word_listening":
        state.wake_word_listening = body.listening;
        break;
      case "mapping": {
        // the robot answers once the service does
        const error = mappingCommand(body.command);
        if (!error && ["idle", "start_mapping", "localize"].includes(body.command.op)) finishNavigation("tracking_unavailable");
        setTimeout(() => {
          socket.send(JSON.stringify({ type: "mapping_reply", op: body.command.op, error }));
          if (!error && ["save_map", "delete_map"].includes(body.command.op)) socket.send(JSON.stringify(mapsMessage()));
          broadcast();
        }, 300);
        break;
      }
      case "mapping_list_maps":
        socket.send(JSON.stringify(mapsMessage()));
        break;
      case "mapping_get_map": {
        const points = body.map_id ? savedMaps.get(body.map_id) : mapper.mode === "mapping" ? mapper.points : savedMaps.get(mapper.map_id);
        if (points?.length >= 30) socket.send(JSON.stringify({ type: "mapping_map", map_id: body.map_id ?? null, request_id: body.request_id, points: points.flat().map(rounded) }));
        else socket.send(JSON.stringify({ type: "mapping_reply", op: "get_map", error: { code: body.map_id ? "map_not_found" : "map_uninitialized", message: "no map" } }));
        break;
      }
    }
    broadcast();
  });
  socket.on("close", () => {
    console.log("browser disconnected");
    clients.delete(socket);
    if (navigationOwner === socket) finishNavigation("stopped");
  });
});
console.log(`Mock Hopper on ws://localhost:${PORT}/ws`);
