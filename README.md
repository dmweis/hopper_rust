# Hopper Rust

[![codecov](https://codecov.io/gh/dmweis/hopper_rust/branch/main/graph/badge.svg)](https://codecov.io/gh/dmweis/hopper_rust)
[![Rust](https://github.com/dmweis/hopper_rust/workflows/Rust/badge.svg)](https://github.com/dmweis/hopper_rust/actions)
[![Arm build](https://github.com/dmweis/hopper_rust/actions/workflows/arm-cross-compile.yml/badge.svg)](https://github.com/dmweis/hopper_rust/actions/workflows/arm-cross-compile.yml)
[![Security audit](https://github.com/dmweis/hopper_rust/workflows/Security%20audit/badge.svg)](https://github.com/dmweis/hopper_rust/actions)
[![Private docs](https://github.com/dmweis/hopper_rust/workflows/Deploy%20Docs%20to%20GitHub%20Pages/badge.svg)](https://davidweis.dev/hopper_rust/hopper_rust/index.html)

Rewrite of [Hopper's](https://github.com/dmweis/Hopper_ROS) body controller and kinematics unit in Rust

Hopper Rust works with two services that run beside it on the robot and talk to it over Zenoh:

* [hopper-lidar-mapping](https://github.com/dmweis/hopper-lidar-mapping): 2D LiDAR mapping and localization, controlled from the Map tab of the web interface.
* [wakeword](https://github.com/dmweis/wakeword): "Hey Hopper" wake word detection and transcription for the voice assistant.

## [Click here for more images](https://davidweis.dev/robotics/2019/09/21/HopperGallery2019.html)

[![Hopper](https://github.com/dmweis/Hopper_ROS/raw/master/images/ucreate_pretty.JPG)](https://davidweis.dev/robotics/2019/09/21/HopperGallery2019.html)

## [Click here to see live CAD model!](https://davidweis.dev/robotics/2019/06/22/HopperModels.html)

[![Cad model can be viewed here](https://github.com/dmweis/Hopper_ROS/raw/master/images/hopper_cad.jpg)](https://davidweis.dev/robotics/2019/06/22/HopperModels.html)

## [Click here for videos](https://www.youtube.com/playlist?list=PL2rJqSX7Z5cFj5UM5ozf1wcm_McQg75ch)

[![Hopper climbing obstacle](https://img.youtube.com/vi/faWG_BYd5a0/0.jpg)](https://www.youtube.com/playlist?list=PL2rJqSX7Z5cFj5UM5ozf1wcm_McQg75ch)

Hopper (Named after Grace Hopper) is a 3D printed hexapod robot running on ROS.  
It's brain is a Raspberry Pi 3 running ~~Ubunut Xenial with ROS Kinetic~~ Slowly porting into pure Rust.  
The platform is modeled and 3D printed by me and is still a work in progress. It's heavily inspired by [PhantomX Hexapod from Trossen robotics](http://www.trossenrobotics.com/phantomx-ax-hexapod.aspx)

CAD design files can be found [here](https://github.com/dmweis/hopper_design)  
They may be outdated. If you'd like current file you can email me [here](mailto:dweis7@gmail.com)

## Dependencies

In case build fails with alsa-sys build stepa you want to install dev dependencies for `alsa`.  
On debian the package is called `libasound2-dev`.  

You may also need `libssl-dev` depending on which ssl library you are using.  
And `libudev` - `libudev-dev` on Ubuntu

```bash
sudo apt install libssl-dev libasound2-dev libudev-dev -y


# camera
sudo apt install libv4l-dev libclang-dev -y
```

## Audio on raspberry pi

depending on if you are running as user or system you'll want to have the following config

```shell
pcm.!default {
    type hw
    card 1
}
ctl.!default {
    type hw
    card 1
}
```

either in `~/.asoundrc` or `/etc/asound.conf`

## Face IMU

The BNO055 IMU streams data through the face controller's serial port
(`base.face_port`, normally `/dev/hopper_face`). Set `HOPPER_ENABLE_IMU=1` for
the Hopper process to enable tilt detection and telemetry on `hopper/status/imu`.

The default up axis for the face IMU is `[0.0, 0.0, -1.0]`. Existing configs
with `imu.serial_port: /dev/hopper_imu` and the old `[0.0, 0.0, 1.0]` axis
automatically use the face default. To configure a different mounting, remove
the old `imu.serial_port` setting and set `imu.up_axis` explicitly.

## Odometry

Hopper publishes a dead reckoned body pose on `hopper/odometry/v1` (`odometry.topic`) at 25 Hz
for the LiDAR mapping service. Translation comes from the motion of the feet the gait keeps on the
ground, which is only a rough guess. Yaw integrates the face IMU's gyro around the measured up
direction while its gyro calibration is at least `odometry.min_gyro_calibration`, and the gait's
turning otherwise. `yaw_source` says which one it is. That needs the IMU enabled with
`HOPPER_ENABLE_IMU=1`. `imu.forward_axis` (for roll and pitch) and `imu.yaw_sign` haven't been
checked on the robot yet: turning left should make `pose.yaw_rad` grow.

## Face tracking

With face tracking on (the switch on the web interface's Actions page), Hopper turns and tilts its body to look at the nearest face it sees with the camera.
It's a port of `hopper_face_detection` from [Hopper_ROS](https://github.com/dmweis/Hopper_ROS) with the same parameters, kept simple for the Raspberry Pi 3:
a Haar cascade (`haarcascade_frontalface_default.xml`) finds the biggest face, `goodFeaturesToTrack` picks up to 200 points on it,
and Lucas-Kanade optical flow follows the points until every one is lost. Then it looks for a face again.
Every frame the body turns 2° times how far the face is from the center of the image (−1 to 1), up to 18° left or right, 20° up and 12° down.

The eyes breathe red while there's no face, purple while following one, and blue once it's centered.
Posing the body from the web remote or the Steam Controller takes over from face tracking until the pose ends.
Turning face tracking off makes the body look straight ahead again and puts the eyes back.
It's off whenever Hopper starts. Voice commands can turn it on and off too (the `enable_face_tracking` function).
The camera only runs while face tracking is on or something subscribes to `hopper/camera/image`, and is off the rest of the time.

Face tracking needs OpenCV, so it's behind the `face_tracking` cargo feature and only builds on Linux.
The Dockerfile builds a static OpenCV with only the modules it uses and links it into the hopper binary, so the robot doesn't need OpenCV installed.
It logs how fast it runs every 10 seconds while it's on (`Face tracking rate` in `journalctl -u hopper-rust`).

## Test OpenAI without the wake word

Run these on Hopper with the Zenoh 0.11 CLI. The CLI discovers Hopper's loopback port with multicast scouting. Start the subscriber in one shell to see the reply and conversation history.

```shell
z_sub --raw -k hopper/openai/diagnostics/history
```

Send a text command from another shell.

```shell
z_put -k hopper/openai/simple/text/command \
  -v 'Reply with "Hopper check passed". Keep the robot still and do not call tools.'
```

## Web interface

The hopper binary serves a remote control page on port 8080, made for phones: open `http://hopper:8080` (over the local network or Tailscale).
On an iPhone, *Add to Home Screen* gives it a full screen app.

* **Drive**: left stick walks, right stick turns. *Pose* mode shifts and tilts the body instead. Stand, sit and fold, regular and fast speed.
  On a laptop: WASD or the arrow keys walk, Q and E turn, Space stops.
* **Settings**: gait and every walking setting from the table below, body height, servo compliance and speed, and a button that resets them all to the startup defaults.
  Settings aren't saved, so restarting the service also resets them.
* **Actions**: moves and dances, face color and animation, sounds and speech, separate LiDAR and high five switches, and a [face tracking](#face-tracking) switch.
* **Map**: controls the [LiDAR mapping service](https://github.com/dmweis/hopper-lidar-mapping) running beside Hopper.
  Start mapping, save the map under a name, localize against a saved map, and delete maps. The page draws the map and where Hopper is in it.
  Localizing searches the whole map for Hopper by default. Turn that off to enter a starting position instead.
  Leaving a mapping run with unsaved points asks first. After the mapping service restarts, it localizes against the last map again.
  **Walk to a destination** by localizing on a saved map, standing Hopper up, and turning high fives off. Tap a point up to 30 m away, then select **Walk**. Hopper follows the path the mapping service plans (drawn dashed on the map), asks for a new one every couple of seconds and walks around obstacles without turning. Use **Stop** to end the move.
  **Recordings** records raw LiDAR scans in the mapping service's HPLIDAR format for replaying offline, plus the computed poses while mapping or localizing. Recordings can be downloaded or deleted from the page.

Map navigation requires both Hopper and the LiDAR mapping service to support local clearance. Hopper holds its heading and walks slowly toward the marker. It tries nearby headings up to 60° either side of the target when an obstacle blocks the direct route. If none has at least 15 cm of clearance, Hopper waits for a clear heading. It ends the attempt after eight seconds without progress and considers a destination reached within 15 cm.

Keep the Map tab open and visible while walking. Hopper stops when the controlling browser leaves, LiDAR tracking goes stale, the map changes, or a manual control takes over. The planner handles short local detours. Use manual control for routes that require going around a corner or backing away from a dead end. Test on a supervised, level floor with open space. Objects below the LiDAR scan and drop-offs can escape detection.

The recordings also have a plain HTTP API for scripts and AI agents. Errors are `{"ok": false, "error": {"code", "message"}}`.

```shell
curl http://hopper:8080/api/mapping/status                 # mapping service status, including the running recording
curl http://hopper:8080/api/recordings                     # recordings, newest first
curl -X POST http://hopper:8080/api/recordings/start       # optional body: {"recording_id": "hall-loop"}
curl -X POST http://hopper:8080/api/recordings/stop
curl -O http://hopper:8080/api/recordings/hall-loop.hplidar
curl -O http://hopper:8080/api/recordings/hall-loop.poses.jsonl
curl -X DELETE http://hopper:8080/api/recordings/hall-loop
```

`just pull-recordings` in hopper-lidar-mapping downloads every new recording into its `data/recordings/`.

High fives need the LiDAR, so turning high fives on also turns the LiDAR on, and turning the LiDAR off stops high fives.
The LiDAR also turns on when the mapping service starts mapping, localizing or recording, and off when it stops all of them, unless high fives are on.
The Steam Controller's D-pad left and the voice command switch high fives and the LiDAR together, but leave the LiDAR on while the mapping service is using it.

Safety:

* The browser repeats drive commands while a stick is held. If they stop for 400 ms (connection lost, phone locked, tab hidden) or the browser that was driving disconnects, Hopper stops walking.
* Letting go of the sticks stops the robot. On a laptop, Space or Escape also stops it and ignores input until every key is released.
* The Steam Controller keeps working. It takes over as soon as it moves the robot, and settings changed in either one apply to both.
  Changing the gait, speed or balance from the page announces it out loud, like the Steam Controller does.

Configure it in `settings.yaml`:

```yaml
web:
  enabled: true
  listen: "0.0.0.0:8080"
# the mapping service's zenoh prefix, service.prefix in its settings
mapping:
  enabled: true
  prefix: "hopper/lidar/mapping/v1"
```

The frontend lives in `web/` (Preact, TypeScript, Vite). `just build-docker` builds it, and `build.rs` embeds `web/dist` in the binary.
For working on it locally, with Node installed:

```shell
just web-mock   # fake robot on port 8090, logs what the page sends
just web-dev    # http://localhost:5173, proxies to the fake robot
HOPPER=http://hopper:8080 just web-dev   # or to the real robot
just web        # build web/dist, then cargo build embeds it
```

The messages are defined in `src/web/protocol.rs` and mirrored in `web/src/protocol.ts`.

## Configuring walking over Zenoh

Run these commands on Hopper, for example in an SSH session.

```shell
z_put -k "hopper/command/simple/walking_config" -v "max_step_distance_m: 0.03"
z_put -k "hopper/command/simple/walking_config" -v "step_time_ms: 360"
z_put -k "hopper/command/simple/walking_config" -v "gait: ripple"
z_put -k "hopper/command/simple/walking_config" -v "balance: true"

z_sub -k hopper/status/simple/walking_config --raw

z_sub -k hopper/tracing/full --raw

```

`step_time_ms` is the duration of one step (for the original tripod) or one leg swing (for the other gaits) in milliseconds.
Before the step timing fix the original tripod divided by the step time twice, so values tuned before then need lowering:
the old default of 600 behaved like 360 and 400 like 160.

## Gaits

Hopper has three gait implementations:

* **Original tripod** (`original_tripod`, the default): the step based tripod in `motion_controller/walking.rs`.
* **Phase based gaits** (`tripod`, `staggered_tripod`, `tetrapod`, `ripple`, `wave`) in `motion_controller/gait.rs`.
  They use the gait tables of the Phoenix hexapod code with their own foot movement: grounded feet move as one rigid body so they don't drag.
* **Phoenix style gaits** (`phoenix_tripod8`, `phoenix_tripod6`, `phoenix_tripple12`, `phoenix_tripple16`, `phoenix_ripple12`, `phoenix_wave24`) in `motion_controller/phoenix.rs`.
  A gait engine and balance mode that work like the ones in the Phoenix hexapod code.

Settings on the walking config topic, in addition to the ones above:

| key | values | what it does |
|---|---|---|
| `gait` | gait names above | gait to walk with |
| `balance` | `true`/`false` | shift the body over the grounded feet, on both the phase based and the Phoenix style gaits |
| `balance_strength` | 0.0 to 1.0 | how far balance shifts the body |
| `swing_scale` | 0.5 to 1.0 | phase based gaits only: scales how much of the cycle each leg spends in the air |
| `vertical_lift` | 0.0 to 0.3 | phase based gaits only: portion of each swing end where the foot only moves vertically |

Advanced settings. Their defaults are the values Hopper was tuned with, values outside the range are clamped on the robot.
Balance settings apply right away, swing settings when the robot starts walking.

| key | default | values | what it does |
|---|---|---|---|
| `lift_boost` | 1.0 | 1.0 to 3.0 | phase based gaits only: how quickly a swinging foot reaches full height. The height follows `min(1, lift_boost * sin(pi * progress)) * step_height`. Aggressive leg lift raises it to at least 2.0 |
| `max_balance_shift_m` | 0.025 | 0.0 to 0.035 | phase based gaits only: furthest balance may shift the body. More shift brings feet closer to the IK reach limit |
| `balance_shift_speed_mps` | 0.15 | 0.05 to 0.3 | phase based gaits only: how fast balance shifts the body in m/s |
| `balance_lookahead` | 0.25 | 0.0 to 0.5 | phase based gaits only: how far ahead balance plans, as a portion of the cycle. Never more than 0.9 of the swing time |
| `max_balance_lookahead_s` | 0.3 | 0.1 to 0.5 | phase based gaits only: longest balance look ahead in seconds |
| `balance_shift_penalty` | 0.05 | 0.0 to 0.2 | phase based gaits only: preference for not shifting the body |
| `direction_deceleration_m` | 0.1 | 0.02 to 0.2 | phase based gaits only: how quickly walking slows down, in meters of half stride per cycle |
| `rotation_deceleration_deg` | 60 | 10 to 120 | phase based gaits only: how quickly turning slows down, in degrees per cycle |
| `phoenix_balance_center_height_m` | 0.15 | 0.05 to 0.3 | Phoenix style gaits only: height of the virtual center balance angles are measured around. Phoenix's value, Hopper's body is about 0.10 m off the ground |
| `phoenix_home_position_limit_m` | 0.002 | 0.001 to 0.005 | Phoenix style gaits only: legs closer than this to neutral count as home, which decides when walking stops. Applied when the robot starts walking. Feet left off neutral slide there after the stop |
| `phoenix_home_rotation_limit_deg` | 2 | 1 to 5 | Phoenix style gaits only: rotation part of the home limit |
| `phoenix_balance_delay` | `false` | `true`/`false` | Phoenix style gaits only: Phoenix's `BALANCE_DELAY`, each gait step lasts 100 ms longer while balance is on |
| `non_walk_step_height_m` | 0.03 | 0.01 to 0.05 | step height when standing up and sitting down |
| `body_translation_step_m` | 0.004 | 0.001 to 0.008 | how far the body moves towards a new pose per 20 ms tick |
| `body_rotation_step_deg` | 1 | 0.25 to 3 | how far the body turns towards a new pose per 20 ms tick |

### Phoenix gait tables

`phoenix_gait_tables` replaces the gait tables of the Phoenix style gaits, by gait name.
Gaits left out keep their table. An edited table is used the next time the robot starts walking.
Send the original table to go back to it, the web interface has a button for that.

```yaml
phoenix_gait_tables:
  phoenix_ripple12:
    steps_in_gait: 12
    nr_lifted_positions: 3
    front_down_position: 2
    lift_div_factor: 2
    tl_div_factor: 8
    half_lift_height: 3
    leg_numbers: { left_front: 9, right_front: 3, left_middle: 5, right_middle: 11, left_rear: 1, right_rear: 7 }
```

The fields are Phoenix's `StepsInGait`, `NrLiftedPos`, `FrontDownPos`, `LiftDivFactor`, `TLDivFactor`, `HalfLiftHeigth` and `GaitLegNr`.
The robot rejects a table, logs why and keeps the old one unless:

* leg numbers are 1 to `steps_in_gait`, `tl_div_factor` is at least 1 and less than `steps_in_gait`
  and `nr_lifted_positions` is 1, 2, 3 or 5
* in simulation every leg touches down once per cycle and covers exactly one stride while on the ground,
  at least three feet are down at all times and the robot comes to a stop

Steam Controller buttons:

| button | action |
|---|---|
| right paddle | next gait |
| left paddle | toggle regular and fast walking speed |
| left stick click | toggle balance |
| Steam button | switch between the same gait on the phase based and the Phoenix style engine |

### Credits

The phase based and Phoenix style gaits are inspired by the gait engine of the [Phoenix hexapod code by Kurt Eckhardt (KurtE)](https://github.com/KurtE/Arduino_Phoenix_Parts).
