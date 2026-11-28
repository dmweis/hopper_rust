// Pretend to be Hopper for working on the web interface without the robot.
//
//   npm run mock   (WebSocket on :8090)
//   npm run dev    (Vite proxies /ws to the mock)
//
// Logs every message the browser sends. Implements the dead man's switch
// like the robot so the timeout can be tried out.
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
  },
  drive_repeat_ms: DRIVE_TIMEOUT_MS / 5,
};

const state = {
  control: {
    walking: {
      max_step_distance_m: 0.025, step_time_ms: 360, step_height_m: 0.03, max_yaw_rate_deg: 15,
      aggressive_leg_lift: false, gait: "original_tripod", balance: false, balance_strength: 1,
      swing_scale: 1, vertical_lift: 0,
    },
    fast_walking: false,
    height_offset_m: 0,
    driver: "idle",
    compliance_slope: 64,
    motor_speed: 1023,
  },
  motion: { body_state: "grounded", voltage: 12.1, loop_rate_hz: 50 },
  lidar_active: false,
};

const { driver: _driver, ...defaults } = structuredClone(state.control);

let lastDrive = null;
const clients = new Set();
const broadcast = () => {
  const message = JSON.stringify({ type: "status", ...state });
  clients.forEach((client) => client.send(message));
};

setInterval(() => {
  if (lastDrive && Date.now() - lastDrive > DRIVE_TIMEOUT_MS) {
    console.log("dead man's switch: stopping");
    lastDrive = null;
    state.control.driver = "idle";
    broadcast();
  }
}, 50);
setInterval(broadcast, 1000);

const server = new WebSocketServer({ port: PORT, path: "/ws" });
server.on("connection", (socket) => {
  console.log("browser connected");
  clients.add(socket);
  socket.send(JSON.stringify(hello));
  broadcast();
  socket.on("message", (data) => {
    const message = JSON.parse(String(data));
    const { type, ...body } = message;
    if (type !== "drive" && type !== "pose") console.log(type, body);
    switch (type) {
      case "drive":
      case "pose":
        if (!lastDrive) console.log(type, body);
        lastDrive = Date.now();
        state.control.driver = "web";
        break;
      case "stop":
        lastDrive = null;
        state.control.driver = "idle";
        break;
      case "body_state":
        state.motion.body_state = body.state;
        break;
      case "walking_config":
        Object.assign(state.control.walking, body);
        break;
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
        state.lidar_active = body.active;
        break;
    }
    broadcast();
  });
  socket.on("close", () => {
    console.log("browser disconnected");
    clients.delete(socket);
  });
});
console.log(`Mock Hopper on ws://localhost:${PORT}/ws`);
