# Sim-to-Real Test Plan — Mobile Sock-Grasp (step by step)

Validates the `feature/sim2real-hardware-bringup` work
([gap analysis](./sim2real-gap-analysis.md) ·
[implementation plan](./sim2real-implementation-plan.md)) from a clean build all the
way to a full hardware pick.

**Golden safety rules (read before powering anything):**
1. **Wheels OFF the ground** until Phase 5b. **Arm clear of obstacles/people**
   until you trust it.
2. Keep a hand on the **power kill** (battery disconnect / e-stop). The ONLY
   software failsafe is `robot_controller`'s 1.0 s cmd_vel watchdog — it does NOT
   protect the arm.
3. **Read-only before motion.** Never enable servo torque before pinging
   (Phase 2). Never run `hardware:=serial` before `hardware:=mock` passes.
4. One joint / small amplitude / low speed first. Escalate only after each step
   passes.
5. The Feetech wire protocol in the driver is **assumed, not verified** — Phase 2
   + 3a are the gates that confirm it before any ros2_control torque.

Legend: ✅ = pass criterion · ⛔ = abort/rollback if seen · 🔧 = uses the
`hardware-test` MCP tools.

## Automated state check — `tools/robot_check.py`

Everything in this plan that a script can judge runs in one command. Use it before and after
any hardware session; it is the quickest way to know the robot's state.

```bash
python3 src/jetank_ros_main/tools/robot_check.py            # read-only, ~3 min, nothing moves
python3 src/jetank_ros_main/tools/robot_check.py --quick    # skip the mock grasp
python3 src/jetank_ros_main/tools/robot_check.py --tests    # also the full colcon test suite
python3 src/jetank_ros_main/tools/robot_check.py --motion   # + arm, gripper, track checks (asks first)
pixi run check                                              # same as the first line
```

- **Covers:** 0.3–0.6, 1.1–1.2, 2.1–2.6 (battery, I2C, all five servos read-only), 3a.1–3a.4,
  5.0 (motor outputs off at rest), 5a.1/5a.4, 6.0–6.4, 9.1–9.4, 10.1/10.3, 13.1, 14.1–14.2,
  blockers B2/B3/B4; with `--motion` also 3b.1/3b.3, 4.2, and the DC motor test 5a.2/5a.3/5a.5:
  forward, backward and both spins, each judged on the PCA9685 direction/PWM channels, the
  INA219 current rise, and the watchdog stop.
- **Safety:** a stack the script starts runs on private ROS domain 87, servos mocked, web drive
  output sent to a dead topic. `--motion` needs a terminal and a typed `yes` before torque and
  before each motion group; the arm goes limp when the run ends.
- **Output:** one line per check (PASS / FAIL / WARN / SKIP with the measured value), a summary,
  exit code 0 only when nothing fails, and `~/jetank_checks/check-<time>.json` plus launch logs.
- **Not automated:** 6.6, 7–8, 9.4 tilt test, 11, 12, browser-side 13.x, 15.4 — the script lists
  them as SKIP so a green run is not mistaken for a full pass.

---

## Whole-robot status board — 2026-10-11

The plan now covers **every part of the robot**, not only the sock-grasp path.
Phases 0–8 are the original grasp path; **Phases 9–15 are new** (IMU, lidar,
SLAM, Nav2, web control, detection setup, board peripherals). Status below is
**measured** on 2026-10-11 with no motion (servos mocked) unless marked
*from log*. Details: execution log at the end of this file.

| # | Part | Phase | Status 2026-10-11 | What it means / next action |
|---|------|-------|-------------------|-----------------------------|
| 1 | Workspace build + unit tests | 1 | ✅ 383 tests, only offline `xmllint` fails | Software baseline is green |
| 2 | **Battery / power rail** | 0.5 | ✅ 12.57 V (was 0.84 V earlier on 10-11; pack reconnected) | — |
| 3 | Servo bus (arm + gripper + camera tilt) | 2 | ✅ all 5 answer 10/10 at 6.5–6.6 V, err 0 (after the servo supply was restored) | Next: Phase 3b on real servos |
| 4 | Arm via ros2_control + MoveIt (mock) | 3a | ✅ controllers active, `/joint_states` 50 Hz, preset grasp SUCCEEDED (13 s, no gripper wait) | Software path works; real servos blocked by #2 |
| 5 | Arm on real servos | 3b–4 | 🔶 3b ✅ (incl. directions); Phase 4 ⏳ | Next: Phase 4 |
| 6 | Drive base + DC motors | 5 | ✅ 5a (wheels off ground): directions confirmed by eye, outputs, current, watchdog, odom ✅; spin only 11 % duty ⚠ | Next: 5b on the floor — check that spins still turn (B9) |
| 7 | Stereo camera | 6 | ✅ BGRx 4-channel, disparity 29.7 Hz / 19 ms, points 30 Hz / 22 ms | Raw `image_raw` **not published** with the shipped config — see blocker B3 |
| 8 | IMU (ICM-20948) | 9 | 🔶 100 Hz, |a| = 10.04 m/s², gyro ≈ 0 | Gravity is on **−Y** but URDF `imu_link` is unrotated → mounting/axis check needed |
| 9 | Lidar (RPLidar C1) | 10 | ✅ `/scan` 9.97 Hz | Plugged in, healthy |
| 10 | SLAM (slam_toolbox) | 11 | ⏳ not run on hardware this round | Needs drive (#2) to build a map |
| 11 | Nav2 + AMCL | 12 | ⏳ not run on hardware | Needs a saved map + drive |
| 12 | Web control UI | 13 | ✅ HTTP 200 in 3 ms; teleop/map/capture not exercised | Browser-side tests are manual |
| 13 | Sock detection | 14 | ⛔ no model (`~/models` missing), ultralytics only in `-e detect`, raw image topic absent | Blocks Phases 6.5–8 |
| 14 | Segmentation → 3D | 6.6 | ✅ *from 09-27* (synthetic detection, server responds) | Real run needs #13 |
| 15 | Approach + coordinator pipeline | 7–8 | ⏳ never run on hardware | Blocked by #2, #13 and blocker B2 |
| 16 | Battery telemetry (INA219) / OLED | 15 | ⚪ hardware present (0x41, 0x3C), **no code uses them** | Nothing to test in software |
| 17 | Mission (navigate→pick→deposit) | — | ⚪ `jetank_mission` package is not in `src/` | `/mission/*` web routes disabled |

Legend: ✅ pass · 🔶 partial · ⏳ not yet run · ⛔ blocked/failing · ⚪ not implemented

**Order of work from here:** 0.5 power → 2 servo presence → 3b/4 arm → 5 base →
9 IMU mount → 10/11 lidar + SLAM map → 12 Nav2 → 13 web → 14 detection → 6.5–8 pick.

### Status update — 2026-11-25 / 2026-11-28 (rows that changed; fix phases F-1–F14 are in "Fix & bring-up plan (2026-11)")

Measured by `check --motion` on 2026-11-25 15:31 (53 pass, 5 fail, 5 warn) and
`check --no-ros` at 19:30 (servos silent). Rows not listed are unchanged.

| # | Part | Status now | Fix phase |
|---|------|-----------|-----------|
| 3 | Servo bus | FAILING: all 5 servos silent since about 15:57 on 11-25, pack 12.58 V, idle shunt 0.26 mV (was 2.4–3.9 mV with the servos live) | F0 (B19) |
| 5 | Arm on real servos | 3b passed at 15:31 (S1–S3 ±0.1 rad); gripper close OK, open to 0.04 m timed out | F0, F3 (B12, B13) |
| 6 | Drive base | 5a passes except one intermittent watchdog FAIL (backward); spin 11 % duty; 5b never run | F2, F4 (B11, B14) |
| 7 | Stereo camera | passes under system ROS (29.2 Hz disparity); `install_sys` rebuilt 11-06 | F6 (B15, B20) |
| 12 | Web control | page loads; teleop / map / grab on hardware not exercised | F5, F7 (B17) |
| 13 | Sock detection | detect env installed; no model; detector cannot read the compressed stream | F6, F9, F10 (B5, B15, B16) |
| 15 | Approach + pick | blocked by B2, B4, no model | F1, F11 |
| 17 | Mission | package listed in `jetank.repos`, never cloned here | F12 (B6) |

---

## Phase 0 — Pre-flight (bench + environment)

| # | Step | Pass ✅ / Abort ⛔ |
|---|------|---------------------|
| 0.1 | Robot on bench, **wheels off ground**, arm folded to a safe rest pose, clear radius. | ✅ stable, nothing in arm sweep |
| 0.2 | Battery charged; kill-switch within reach; know how to cut power. | ✅ rehearsed once |
| 0.3 | User groups for device access: `groups` shows `i2c gpio dialout`. If not: `sudo usermod -aG i2c,gpio,dialout $USER` then re-login. | ✅ all three present |
| 0.4 | Devices present: `ls -l /dev/i2c-7 /dev/ttyTHS1` (and lidar `/dev/ttyUSB0` if used). | ✅ exist & readable ⛔ missing → check wiring/overlay |
| 0.5 | **Pack voltage** (read-only): 🔧 `i2c_read_register` bus 7, addr `0x41`, reg `0x02`, 2 bytes → V = (raw >> 3) × 4 mV | ✅ 11.1–12.6 V (3S) ⛔ < 10.5 V → charge/connect pack; **do not continue to servo or motor tests** |
| 0.6 | Power mode: `nvpmodel -q` | ✅ note mode (15 W today; MAXN SUPER gives more CPU for perception) |

---

## Phase 1 — Static / off-robot verification (no actuator power)

Pure software; safe to run anywhere. Most already passed during implementation —
re-run on the target Jetson.

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 1.1 | Build the branch | `~/.pixi/bin/pixi run build` | ✅ all packages finished, 0 failed |
| 1.2 | Unit/lint tests | `pixi run test && pixi run test-results` | ✅ no new failures (pre-existing `xmllint package.xml` only) |
| 1.3 | xacro selects correct plugin per mode | `pixi run bash -lc "source install/setup.bash && xacro src/jetank_description/urdf/jetank_ros2_control.urdf.xacro use_sim:=false hardware:=mock \| grep -m1 plugin"` (repeat `serial`, `use_sim:=true`) | ✅ mock→GenericSystem, serial→JetankSerialHardware, sim→IgnitionSystem; **bare (no args)→mock** |
| 1.4 | Plugin discoverable | `pixi run bash -lc "source install/setup.bash && ros2 control list_hardware_components"` after 1.5, or check `libjetank_serial_hardware.so` in `install/jetank_motor_control/lib/` | ✅ library present + plugin resource registered |
| 1.5 | Launch files parse | load `mobile_grasp_hw.launch.py` + `unified.launch.py hardware:=serial` with `--show-args` / dry import | ✅ no exceptions |

---

## Phase 2 — Hardware presence (READ-ONLY probes) 🔧

No torque, no motion. Confirms the buses + the (assumed) Feetech protocol before
ros2_control ever touches a servo. Use the `hardware-test` MCP tools.

| # | Step | Tool / Command | Pass ✅ / Abort ⛔ |
|---|------|----------------|---------------------|
| 2.1 | Scan I2C bus 7 and bus 1 | 🔧 `i2c_scan` bus 7, bus 1 | ✅ bus 7: `0x60` PCA9685 (+`0x70` all-call), `0x41` INA219, `0x3C` OLED; bus 1: `0x68` ICM-20948 ⛔ absent → wiring/bus |
| 2.2 | Probe PCA9685 | 🔧 `pca9685_probe` | ✅ responds |
| 2.3 | Ping each servo (1–3 arm, 4 gripper, 5 camera tilt) | Raw SCS ping (header `FF FF id 02 01 chk`, read-only) on `/dev/ttyTHS1` @ 1 Mbps — the MCP `feetech_servo_ping` is broken (`sms_sts` ImportError) and its motion bounds assume 12-bit servos: **do not use the MCP servo motion tools** | ✅ all reply ⛔ any silent → **STOP**: wrong baud/ID/protocol; do NOT proceed to serial ros2_control |
| 2.4 | Ping gripper servo | 🔧 `feetech_servo_ping` ID **4** | ✅ replies |
| 2.5 | Read present position + **voltage** | SCS read 8 bytes from `0x38` (pos, speed, load, volt, temp) | ✅ position 0–1023 (SCS15, centre 512); **voltage ≥ 6.0 V** ⛔ < 6 V → servo rail under-powered (go back to 0.5) |
| 2.6 | PCA9685 (drive motor PWM) | 🔧 `pca9685_probe` bus 7 `0x60` | ✅ ACKs (MODE1 sleep bit set while idle is normal). No Jetson GPIO is used by any code |

> **Gate:** if 2.3/2.4 fail, the driver's register map/endianness assumption is
> wrong. Fix `feetech_bus.hpp` constants (or baud) and re-probe **before** Phase 3.

---

## Phase 3 — Driver bring-up

### 3a. Mock backend first (NO motors move)

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 3a.1 | Bring up MoveIt with mock | `ros2 launch jetank_moveit_config moveit_bringup.launch.py hardware:=mock use_sim_time:=false` | ✅ `ros2_control_node` starts |
| 3a.2 | Controllers active | `ros2 control list_controllers` | ✅ `joint_state_broadcaster`, `arm_controller`, `gripper_controller` = `active` ⛔ "joints parameter is empty" → **CM 2.54 blocker** (see gap analysis §3.1); resolve before serial |
| 3a.3 | Joint states flow | `ros2 topic echo /joint_states --once` | ✅ all arm+gripper joints listed |
| 3a.4 | MoveIt plans + "executes" (no motion) | RViz MotionPlanning → plan & execute a small move | ✅ reports SUCCEEDED, mock joints track |

### 3b. Serial backend — torque + single joint (wheels off ground, arm clear)

| # | Step | Command / Tool | Pass ✅ / Abort ⛔ |
|---|------|----------------|---------------------|
| 3b.1 | Single-joint bounded move OUTSIDE ros2_control first | 🔧 `feetech_servo_move_incremental` on ID 1, small delta | ✅ servo moves expected direction/amount ⛔ runaway → cut power; fix sign/scale |
| 3b.2 | Launch serial ros2_control | `ros2 launch jetank_moveit_config moveit_bringup.launch.py hardware:=serial use_sim_time:=false` | ✅ `on_activate` logs "torque enabled"; no ping errors |
| 3b.3 | State interfaces read real angles | `ros2 topic echo /joint_states --once` then move a joint **by hand is impossible (torque on)** → instead command tiny move | ✅ positions match Phase 2.5 baseline (rad↔tick mapping correct) ⛔ wildly off → fix `offset/direction/ticks_per_rad` params |
| 3b.4 | Tiny commanded move per joint | send a single-point goal to `/controller_manager/follow_joint_trajectory` (controllers are collapsed onto the controller_manager node on this RoboStack build), ≤0.1 rad — or use RViz MotionPlanning | ✅ correct joint, correct direction, stops ⛔ wrong joint/dir → fix servo_id map / direction |

> Calibration loop: tune per-joint `offset` (zero), `direction`, `ticks_per_rad`
> as xacro `<joint>` params until commanded rad == measured pose. These default to
> SCS15 values: centre 512, 1024 ticks over the servo range (S1/S3 `direction=-1`).

---

## Phase 4 — Arm via MoveIt on real servos (arm clear)

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 4.1 | Named-pose move | trigger `home`/`grasp_reach` (small first) via MoveIt | ✅ real arm reaches pose, no jerk on first command |
| 4.2 | Gripper open/close | `ros2 action send_goal /controller_manager/gripper_cmd control_msgs/action/GripperCommand "{command: {position: 0.04}}"` then `0.0` | ✅ jaw opens/closes; current-limited close stalls safely on an object |
| 4.3 | Trajectory tracking | plan+execute a multi-waypoint move | ✅ follows within tolerance, no FollowJointTrajectory abort |
| 4.4 | Joint limits respected | command toward a limit | ✅ clamps, no over-travel/grinding |

---

## Phase 5 — Base + open-loop odometry

### 5a. Wheels OFF ground

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 5a.1 | Motor node up | `ros2 launch jetank_ros_main motor_controller.launch.py` | ✅ "Open-loop odometry enabled" log |
| 5a.2 | Direct drive | `ros2 topic pub -r10 /cmd_vel geometry_msgs/Twist "{linear: {x: 0.05}}"` | ✅ all 4 wheels spin forward ⛔ any reversed → fix motor sign |
| 5a.3 | Watchdog stop | stop publishing | ✅ wheels stop within ~1 s |
| 5a.4 | Odometry publishes | `ros2 topic echo /odom --once`; `ros2 run tf2_ros tf2_echo odom base_footprint` | ✅ `/odom` streams, TF present |
| 5a.5 | Odom integrates | pub linear.x a few s, watch `/odom` x grow; then angular.z, watch yaw | ✅ x↑ with forward, yaw↑ with rotate (sign sane) |
| 5a.6 | cmd_vel bridge | run `cmd_vel_bridge` (HW params); `ros2 topic pub /cmd_vel_manip geometry_msgs/TwistStamped ...` | ✅ plain `Twist` appears on `/cmd_vel`; wheels move |

### 5b. Wheels ON ground (open area)

| # | Step | Pass ✅ |
|---|------|---------|
| 5b.1 | Drive 0.5 m forward, measure | ✅ odom x within ~10–20% (open-loop drift expected) |
| 5b.2 | Rotate 90°, measure | ✅ odom yaw roughly tracks; note drift magnitude |

> Open-loop odom **will drift** (no encoders). Acceptance = "good enough for the
> short approach servo," not metric accuracy.

---

## Phase 6 — Perception (CSI stereo under SYSTEM ROS2)

The camera node must run under `/opt/ros/humble` (pixi OpenCV lacks GStreamer).
Run this in a **separate terminal sourced to system ROS2**, not pixi.

| # | Step | Command | Pass ✅ / Abort ⛔ |
|---|------|---------|---------------------|
| 6.1 | Both sensors open | `ros2 launch jetank_perception stereo_camera.launch.py` (system ROS2) | ✅ no GStreamer/NVMM errors ⛔ "cannot open" → check `nvarguscamerasrc`, sensor ids |
| 6.2 | Images publish | The shipped config is `compressed_only`: check `/stereo_camera/left/image_raw/compressed` (web UI) — raw `image_raw` only with `publishing.raw_images.compression.mode:=both` | ✅ ~30 FPS at 640×360; startup log prints `Frame channels: 4` (BGRx capture, raw encoding `bgra8`) |
| 6.3 | camera_info correct | `ros2 topic echo /stereo_camera/left/camera_info --once` | ✅ fx≈631, real baseline (NOT default 300/0.06 → would mean calibration URLs didn't expand; always launch via file, never bare `ros2 run`) |
| 6.4 | Disparity valid | `python3 src/jetank_perception/scripts/topic_rate_probe.py disparity` (system ROS). **Do not trust `ros2 topic hz` or the ros2-mcp rate tools for this topic** — they under-report multi-MB messages (showed 0.6 Hz when it was 30 Hz) | ✅ ~30 Hz, p50 latency < 50 ms; also `points` ~30 Hz. If GPU_BM fails to initialise, run with `camera.use_hardware_acceleration:=false` (CPU fallback) |
| 6.5 | Detector (real model) | in the detect env: `pixi run -e detect ros2 launch jetank_detection detect_real.launch.py model_path_real:=/path/sock_real.pt` + lifecycle configure/activate; needs raw `image_raw` (6.2 override) | ✅ `/detections/socks` populated ⛔ no model → detector no-ops (BLOCKER: `sock_real.pt` must exist) |
| 6.6 | Segmentation → 3D | `ros2 action send_goal /segment_socks ...` | ✅ `SockCloud` centroid at plausible metric XYZ in `base_link` |

---

## Phase 7 — Pipeline integration (action servers, no full pick yet)

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 7.1 | Full HW stack | `ros2 launch jetank_ros_main mobile_grasp_hw.launch.py model_path_real:=/path/sock_real.pt` (+ camera in system ROS2). **First fix blockers B2 and B4** (bridge empty teleop topic; duplicate pixi camera) | ✅ comes up staggered, no crashes; `cmd_vel_bridge` stays alive |
| 7.2 | Action servers present | `ros2 action list` | ✅ `/segment_socks`, `/approach_target`, `/grasp_object`, `/mobile_grasp_coordinator/...` |
| 7.3 | Segment only | call `/segment_socks` with a sock in view | ✅ returns a target pose |
| 7.4 | Approach only (clear floor) | call `/approach_target` with a known point | ✅ base drives toward it via `/cmd_vel_manip`→bridge→`/cmd_vel`; stops at tolerance; uses `odom` snapshot |
| 7.5 | Grasp only (place sock at preset reach) | call `/grasp_object` | ✅ arm reaches, gripper closes on sock; verify it actually held (open-loop reports success regardless — confirm visually) |

---

## Phase 8 — End-to-end pick + regression

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 8.1 | One full pick | `ros2 service call /mobile_grasp_coordinator/execute_sock_grasp std_srvs/srv/Trigger` | ✅ FSM SEGMENT→[APPROACH]→GRASP, sock lifted |
| 8.2 | Repeatability | run 8.1 ×10 at varied sock positions | ✅ record success rate; note failure modes |
| 8.3 | Recovery | trigger with no sock / unreachable sock | ✅ aborts cleanly, arm returns to safe pose, base stops |

---

# Part B — Whole-robot subsystems (added 2026-10-11)

Phases 9–15 cover the parts the grasp path above does not. Each phase is
independent unless it says otherwise; run them in this order. Commands run in
`pixi shell` (or `~/.pixi/bin/pixi run …`) with `ROS_DOMAIN_ID=42`, except the
camera, which runs under system ROS (`/opt/ros/humble` + `install_sys`).

## Phase 9 — IMU (ICM-20948, `/dev/i2c-1` 0x68)

| # | Step | Command | Pass ✅ / Abort ⛔ |
|---|------|---------|---------------------|
| 9.1 | Chip present | 🔧 `i2c_read_register` bus 1, addr `0x68`, reg `0x00` | ✅ `0xEA` (WHO_AM_I) |
| 9.2 | Node up + rate | `ros2 launch jetank_navigation imu.launch.py` → `ros2 topic hz /imu/data_raw` | ✅ ~100 Hz; also `/imu/magnetic_field`, `/imu/temperature` |
| 9.3 | Static sanity (robot still, level) | `ros2 topic echo /imu/data_raw --once` | ✅ |accel| ≈ 9.8 m/s²; gyro < 0.02 rad/s on all axes |
| 9.4 | **Axis/mount check** | Tilt the robot nose-down, then left-side-down; watch which accel axis changes sign | ✅ document the mapping. **Known today:** gravity reads on −Y while URDF `base_footprint→imu_link` is unrotated → add the rotation to the URDF imu joint (the IMU is a child of `camera_link`, so it also moves with S1) |
| 9.5 | Gyro sign | Rotate the robot by hand counter-clockwise (seen from above) | ✅ the axis that is vertical in the mounted frame reads positive (REP-103) |
| 9.6 | Range params | — | ⚠ `accel_range`/`gyro_range` in `icm20948.yaml` are **not read** by the node; node default bus is 7 but YAML (correctly) sets 1 |

## Phase 10 — Lidar (RPLidar C1, `/dev/ttyUSB0`)

| # | Step | Command | Pass ✅ / Abort ⛔ |
|---|------|---------|---------------------|
| 10.1 | Device present | `ls -l /dev/serial/by-id/*CP2102N*` | ✅ links to `/dev/ttyUSB0` ⛔ missing → replug USB (it was not enumerated once on 09-26) |
| 10.2 | Node healthy | `ros2 launch jetank_navigation lidar.launch.py` | ✅ log `RPLidar health status : OK` |
| 10.3 | Rate | `ros2 topic hz /scan` | ✅ ~10 Hz |
| 10.4 | Geometry | Put a box 0.5 m in front; `ros2 topic echo /scan --once` (front sector) or view in RViz on the desktop | ✅ range ≈ 0.5 m at the angle that the URDF `laser` frame calls "forward" ⛔ mirrored/rotated → fix `laser` joint yaw |
| 10.5 | Self-hits | Look at the closest ranges with nothing around | ✅ nothing < `min_range` from the robot body/arm (arm in rest pose) |

## Phase 11 — SLAM mapping (needs Phase 5 drive)

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 11.1 | Launch | `pixi run slam -- rviz:=False` (navigation_full → unified: urdf+motor+imu+lidar+slam) | ✅ log shows IMU **and** lidar started (fixed 09-27 `use_sim_time` case bug) |
| 11.2 | Map grows | Drive slowly with the web UI (Phase 13) round a room | ✅ `/map` updates; web map view shows walls; no smeared double walls |
| 11.3 | Loop closure | Return to the start | ✅ map stays consistent |
| 11.4 | Save | Web "Save map" or `bash src/jetank_navigation/scripts/save_map.sh` | ✅ `~/maps/<name>.yaml` + `.pgm` written |

## Phase 12 — Nav2 + AMCL (needs a saved map)

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 12.1 | Launch | `pixi run nav2 -- map:=$HOME/maps/<name>.yaml rviz:=False` | ✅ lifecycle manager: "Managed nodes are active" |
| 12.2 | Localise | Set initial pose (web UI or `/initialpose`); drive a little | ✅ `/amcl_pose` converges near the true pose |
| 12.3 | Short goal | Web "navigate" to a point 1 m away in free space | ✅ arrives within ~0.15 m; no oscillation |
| 12.4 | Obstacle | Put a box on the path | ✅ re-plans around it or stops; never touches it |
| 12.5 | cmd_vel ownership | While Nav2 drives, do **not** use web teleop | ⚠ web teleop and Nav2 both publish `/cmd_vel` with no mux on hardware |

## Phase 13 — Web control (`http://<jetson-ip>:8080`)

| # | Step | Action | Pass ✅ |
|---|------|--------|---------|
| 13.1 | Page loads | Open the URL in a desktop browser | ✅ "JeTank Controller"; HTTP 200 (measured 3 ms on 10-11) |
| 13.2 | Camera stream | Open the camera panel (camera must be running) | ✅ live image; node subscribes to the camera **only while a viewer is connected** (no subscription with the page closed) |
| 13.3 | Teleop (wheels off ground first) | Joystick forward/turn, release | ✅ wheels follow; stop within 0.5 s of release (`cmd_timeout_sec`) |
| 13.4 | Map + pose | Start mapping, open map view | ✅ map PNG updates; robot pose marker moves |
| 13.5 | Capture + label | Capture a frame, open captures, label a box | ✅ JPEG + YOLO label saved under `~/datasets/detection` |
| 13.6 | Grab button | With the arm stack up, press Grab | ✅ calls `/grasp_object`; arm runs the preset grasp |
| 13.7 | Mission routes | — | ⚪ `/mission/*` disabled: `jetank_mission` is not in `src/` |

## Phase 14 — Sock detection setup (blocks 6.5–8)

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 14.1 | Detect env | `pixi install -e detect` then `pixi run -e detect python -c "import ultralytics, torch; print(torch.cuda.is_available())"` | ✅ imports; `True` for GPU on the Orin (aarch64 torch wheel not yet verified) |
| 14.2 | Model file | `ls ~/models/sock_real.pt` | ✅ exists (does **not** today — train or copy one) |
| 14.3 | Raw image input | camera with `publishing.raw_images.compression.mode:=both` | ✅ `/stereo_camera/left/image_raw` publishes (`bgra8`; detector converts to bgr8) |
| 14.4 | Detector lifecycle | `ros2 launch jetank_detection detect_real.launch.py …` → configure → activate | ✅ `/detections/socks` at ≤ 5 Hz (`max_rate_hz`); first goal not slowed by model warm-up |
| 14.5 | Accuracy | 20 frames with a sock at varied positions/lighting | ✅ record precision/recall; note false positives on similar objects |

## Phase 15 — Board peripherals and power

| # | Step | Command | Pass ✅ |
|---|------|---------|---------|
| 15.1 | Pack voltage | Same read as 0.5, at rest and while driving (Phase 5) | ✅ sag < 1 V under drive load |
| 15.2 | Servo rail | Servo voltage from 2.5 at rest and while the arm holds a pose | ✅ ≥ 6 V |
| 15.3 | INA219 / OLED in software | — | ⚪ no node reads them; optional feature: publish `sensor_msgs/BatteryState` from INA219 (0x41) |
| 15.4 | Thermal (long run) | Run camera + Nav2 for 20 min; `tegrastats` | ✅ no throttling; note CPU/GPU temps |

## Optional — Desktop simulation (linux-64 workstation, `-e dev`)

`pixi run -e dev gazebo` and `pixi run -e dev detect` (sim world). Validates the
September simulation fixes (spawner sequencing, physics step 2 ms, controller
dependencies) — not runnable on the Jetson.


## Blockers found 2026-10-11 (code + hardware) — fix before the phase that needs them

The fix for every blocker is planned in "Fix & bring-up plan (2026-11)" below
(column "Fix phase"); B11–B21 were added on 2026-11-28 from code review and the
2026-11-25 check runs.

| # | Blocker | Blocks | Fix | Fix phase |
|---|---------|--------|-----|-----------|
| B1 | **Pack voltage 0.84 V**; servo rail 4.3 V | 2–5, 11–13 motion, 15 | Charge/connect/switch on the 3S pack; re-check 0.5 and 2.5 | resolved 10-11 for the pack; servo rail → B19 |
| B2 | `cmd_vel_bridge` subscribes to the **empty `teleop_topic: ""`** passed by `mobile_grasp_hw.launch.py:106` (only nav/manip are guarded, `cmd_vel_bridge.py:108`) → bridge dies → base never moves in APPROACH | 7.4, 8 | Guard the teleop subscription like nav/manip | F1 |
| B3 | Shipped camera config is `compressed_only` → raw `image_raw` never published; detector, `capture_frames`, `test_cameras` need it | 6.5, 7–8, 14 | Set raw `mode: both` for detection runs, or give the detector a compressed input | F6.3 (detector and `capture_frames` compressed), F6.6 (check); `test_cameras` stays raw-only (residual) |
| B4 | `mobile_grasp_hw.launch.py` includes `unified` without `enable_perception:=false` → a second, pixi-built camera node starts (and fails: no GStreamer in pixi) | 7.1 | Pass `enable_perception: "false"` (camera runs under system ROS) | F1 |
| B5 | No sock model; ultralytics only in `-e detect` | 6.5, 7–8, 14 | Phase 14 | F9, F10 |
| B6 | `jetank_mission` not in `src/` | mission, web `/mission/*` | Restore the package or drop the dependency | F12 |
| B7 | IMU frame mismatch (gravity on −Y, URDF identity) | SLAM/EKF use of IMU | Phase 9.4 → URDF joint rotation | F13 |
| B8 | `grasp.launch.py` and `grasp_poses.yaml` default `use_sim_time: true` | stand-alone grasp on hardware | Override `use_sim_time:=false` (the HW launch already does) | F5.4 (closed by rule: hardware launches override; sim defaults kept) |
| B9 | **To verify on the floor (5b):** spin in place reaches only **11 % duty** per track (tracks did turn off the ground): `max_angular_velocity` 2.0 × track_width 0.11 / 2 = 0.11 m/s of 1.0 max | Nav2 rotations, SLAM turns, base_approach heading | Raise `max_angular_velocity` (≈ 7 rad/s for 40 %) or add a minimum duty for turns; measure the real deadband first | F2 + F4 (see B14) |
| B10 | `motor.cpp` also writes PCA9685 channels 0–3 and never clears them on stop/zero | none today (measured: nothing is wired to 0–3) | Remove the channel 0–3 writes or clear them in `stop()` | F2 |
| B11 | `Motor::stop()` (`motor.cpp:99`) clears only the two direction channels; the PWM channel (8 / 13) keeps its last duty. The watchdog and the destructor both use `stop()`. Check 5a.3 passes only when `pubtest`'s explicit zero Twist (sent right after `MARK WATCHDOG`) wins a race against the snapshot → the intermittent "outputs still on" FAIL | check 5a.3; clean idle state after a kill | `stop()` also zeroes the PWM channel; snapshot before the zero in the check | F-1, F2 |
| B12 | Gripper open: 0.04 m maps to tick 437 = the mechanical end stop; `stall_velocity_threshold` 0.0001 m/s is below one encoder tick per cycle (0.0085 m/s), so a stall is only seen when the reading is perfectly still; velocity is held (not zeroed) on a read miss; no torque limit is written, so a stalled jaw draws stall current | check 4.2; grasp; possibly the servo rail (B19) | Recalibrate with a margin to both stops; realistic stall settings; zero velocity on a read miss; software stall relief (no RAM torque limit exists on SCS15) | F3 |
| B13 | `JetankSerialHardware::read()` keeps the last state on every read miss, logs nothing and always returns OK → a dead servo bus looks like a frozen but healthy arm | every arm phase; diagnosing B19 | Count misses, warn (throttled), return ERROR after sustained loss; latched `/servo_bus/fault` + supervisor, because controller_manager 2.54 keeps controllers active after a read error | F3 |
| B14 | The velocity scale is nominal, not measured: `max_linear_velocity` 1.0 m/s = 100 % duty. Every consumer commands far below the duty that moves the tracks: web turn 1.0 rad/s = 5.5 %, Nav2 `max_vel_theta` 1.0 = 5.5 %, Nav2 `max_vel_x` 0.3 = 30 %, base_approach 0.15 m/s = 15 % and 0.8 rad/s = 4.4 %. `beta` cannot be used as a deadband offset (it is not sign-aware and moves the tracks at zero command) | teleop turns, SLAM, Nav2, APPROACH | Sign-aware minimum duty in `robot_controller`, then measure speed, deadband and effective track width on the floor | F2 + F4 |
| B15 | `sock_detector_node` subscribes raw `sensor_msgs/Image` only; `stereo_camera.launch.py` has no argument to switch the raw mode | 6.5, 7–8, 14 | Compressed input for the detector (recommended) or a `raw_mode` launch argument | F6 |
| B16 | `mobile_grasp_hw.launch.py` starts the detector in the launching (default) env, which has no ultralytics; the `detect` env is a separate solve group; torch in it is a generic PyPI aarch64 build (torch 2.14, `nvidia-*-cu13`) on L4T R36.4.7 / CUDA 12.6, GPU use unverified | 6.5, 7–8, 14 | Detector as its own process; measure `torch.cuda.is_available()` and latency, then decide CPU vs system-ROS GPU | F6 |
| B17 | Web UI on the real robot: `save_map` always writes `~/maps/sim_map`; "Start mapping" launches `slam.launch.py` only (base and lidar must already run); no launch brings up web + arm (`serial`) + `grasp_server` together, so Grab answers 503; the only arm control in the UI is Grab | 11, 13.4, 13.6 | `robot_hw.launch.py`, map name argument | F5, F5.6, F7 |
| B18 | `grasp_server` reports success without checking that anything is held; its default gripper action is `/gripper_controller/gripper_cmd` while the hardware endpoint is `/controller_manager/gripper_cmd`; no drop step exists outside `jetank_mission` | 7.5, 8 | Held check from the gripper result; one default; drop via the mission DEPOSIT | F5, F11, F12 |
| B19 | **Servo-bus power drops out repeatedly** (09-12, 09-26, 10-11, 11-06, 11-25). Root cause never found | every arm, gripper and pick phase | Diagnosis procedure, user does the physical work | F0 |
| B20 | pixi task `stereo-camera` starts the pixi camera (cannot work); the system-ROS start command exists only inside `robot_check.py` | 6, 7, 13.2 | `tools/camera_sys.sh` + pixi task | F6 |
| B21 | Five packages (navigation, motor_control, description, simulation, perception) run `xmllint` against an online schema → 5 failures offline, counted twice by the check's filter | check `--tests` (1.2) | `set(ament_cmake_xmllint_FOUND TRUE)` as the other three packages do | F1 |

---

## Known blockers that will stop this plan (fix first)

These come straight from the gap analysis and bound how far you can get today:

- **`sock_real.pt` does not exist** → Phases 6.5–8 blocked until trained.
- **Feetech protocol unverified** → Phase 2 is the gate; a failed ping there
  blocks Phases 3b–8.
- **CM 2.54 "joints empty"** → may block standalone `controller_manager`
  (Phase 3a.2 / 3b.2) on RoboStack; needed for the arm to execute.
- **No `jetank_mission`** → only affects the full navigate→deposit mission, NOT
  the bare pick in this plan.
- **torch/ultralytics not in env + no TensorRT** → detector backend must be
  installed (Jetson aarch64 wheel) before 6.5.

## Abort / rollback at any phase
1. Cut power (kill switch) — fastest, always safe.
2. `Ctrl-C` the launch; `ros2 lifecycle set /sock_detector deactivate`.
3. Re-home arm in mock before re-attempting serial.
4. Revert: `git checkout main` in the three repos (branch
   `feature/sim2real-hardware-bringup` is isolated).

---

## Fix & bring-up plan (2026-11)

This section now holds only the work needed to make the robot functional.
Everything else moved on 2026-11-28 to [`robustness-followup-plan.md`](./robustness-followup-plan.md), which runs after this plan.

The numbered test phases 0–15 above stay the acceptance tests and are
referenced, not repeated. Blocker IDs (B1–B21) refer to the table above. Phase
ids (F-1 … F14) are unchanged. "Done" means the code is committed on
`fix/real-robot-bringup-2026-11`; see "Implementation log — 2026-11-28" below.
The servo rail is off (see "Servo status — 2026-11-28 15:42"), so the phases
that need the servos wait for F0.

### Definition of done

The robot is functional when all four hold:

1. `pixi run check --motion` on the real servos: 0 FAIL.
2. From the web UI on the real robot: drive and turn the base, and Grab moves the arm.
3. SLAM map built and saved; Nav2 + AMCL reach a goal on that map.
4. Sock pick mission end to end: detect a real sock, approach, grasp, drop.

The required-PASS row set, the `jq` report line and the 0-WARN rule are in the follow-up plan.

### Rules for every phase

- **Environments.** Everything runs in pixi (`pixi run build`, alias `ros_b`)
  except the CSI camera, which is built and run under system ROS with
  `colcon build --packages-select jetank_perception --build-base build_sys --install-base install_sys`.
  Never run a system-ROS colcon into `build/` or `install/` (that broke the
  workspace on 2026-11-06).
- **Git.** Each package is its own repository. Work on a new branch
  `fix/real-robot-bringup-2026-11` in every repository that gets changes,
  branched from its current branch (decided D9, 2026-11-28). One commit per phase per repository, so `git revert <sha>` is
  the rollback. `pixi.toml` is not in git: copy it and `pixi.lock` to
  `pixi.toml.bak-<date>-<reason>` / `pixi.lock.bak-<date>-<reason>` before any edit.
- **Motion.** Every step that moves the tracks or the arm needs the user at a terminal. Tracks off the ground first; on the floor, stay next to the robot. The software stops are the 1 s `robot_controller` watchdog (stop publishing) and Ctrl-C of the launch (fixed in F-1); cutting power is the last resort. Agents prepare and read results; they do not start motion. The web Stop button and the stop path for roaming are in the follow-up plan.
- **Simulator.** The workstation simulation never runs on the powered robot's ROS domain: it publishes `/cmd_vel` and the real `robot_controller` would obey it. Real stacks use domain 42, `pixi run check` its own 87; run the workstation sim on another one (43).
- **Shared machine.** Only one `colcon` / `pixi run build*` and only one `pixi run check` or hardware launch at a time (mutex rule in the Execution Shape). Start long sessions on the Jetson inside tmux, so a dropped SSH connection does not kill the stack.
- **Battery.** Charge the pack before an untethered session: start at ≥ 11.4 V at rest (row 0.5 of `pixi run check --no-ros`).
- **Servos.** Never use the hardware-test MCP servo motion tools (12-bit STS
  assumption; these are SCS15, 10-bit, big-endian, `/dev/ttyTHS1` @ 1 Mbaud).
- **Rates.** Measure large topics with
  `src/jetank_perception/scripts/topic_rate_probe.py`, not `ros2 topic hz`.
- **Each hardware phase ends** with a row in a dated execution log at the end of
  this file.

### Phase overview

| Phase | What (functional) | Status | Needs servos | User needed |
|-------|-------------------|--------|--------------|-------------|
| F-1 | Base driver hotfix: Ctrl-C and node death stop the tracks, a NaN command is a stop | done (code) | no | no |
| F0 | Get the servo rail back | open (hardware) | — | yes (meter, hardware) |
| F1 | Launch and lint blockers B2, B4, B21; servo probe tool; web Origin check | done | no | no |
| F2 | Base driver: clean stop, zero means zero, minimum duty. F2.4: the checker passes with calibrated values | F2.1–F2.3 done; F2.4 open | no | F2.4 verify (tty) |
| F3 | Gripper works: measure both stops, set the calibration and the stall values | driver code done; F3.1, F3.4, F3.5 open | **yes** | yes (tty, measurement) |
| F4 | Simple base calibration on the floor | open | no | yes (floor, tape, stopwatch) |
| F5 | Bring-up launch `robot_hw`, web drive + Grab | open | for Grab on the real arm | verify (tty, floor) |
| F6 | Camera start script, detector compressed input, detector runs | open | no | no |
| F7 | Map a room (`hardware:=mock`, arm strapped) | open | no | yes (drive) |
| F8 | Nav2 reaches a goal on the saved map | open | no | yes (drive) |
| F9 / F10 | Sock dataset and `sock_real.pt` | open | no | yes (capture, label, desktop GPU) |
| F11 | Pick works on hardware | open | **yes** | yes (tty) |
| F12 | Mission works: clone `jetank_mission`, one full mission | open | **yes** | yes |
| F13 | IMU frame | moved to the follow-up plan | — | — |
| F14 | Sim smoke run, merge and push | open | — | yes (workstation, review) |

Dependencies: F0 gates F3, the Grab half of F5, F11 and F12. F2.4 → F4 → F5 verify → F7 → F8. F6 → F9 / F10 → F11 → F12 → F14. F7 and F8 run on `hardware:=mock` and do not need the servos.

---

### F-1 — Hotfix: base driver stops on Ctrl-C and node death, a NaN command is a stop

Done (code) — see Implementation log 2026-11-28. Its hardware tests (Ctrl-C mid-burst, `kill -9` all-off, NaN publish) and the install of the boot service are in the follow-up plan.

---

### F0 — Get the servo rail back (hardware, user does the physical work)

State: the servo rail is off, 0/5 servos answer, pack 12.59 V (see "Servo status — 2026-11-28 15:42"). The rail is the on-board SY8286 buck (≤ 5 A) fed from the 3S pack.

**TODO (parked 2026-12-20, intermittent):** the rail switches between three states across power cycles: good (6.5–6.6 V, 5/5), low (~4.0–4.3 V) and off. In the low state S1, S3, S4, S5 sit below their stored min-voltage limit (reg 15 = 4.5 V; S2 has 4.0 V and is a different model), flag ERR 0x01, answer READ but ignore PING, so the driver and `check` call them missing. Wired power raised the low state from 1/5 to 5/5 answering but still ~4.0 V. In the good state the rail died twice ~0.4 s into a gripper move during `check --motion`. To do when picked up:
- [ ] Meter servo VCC–GND at the board connector and at the SY8286 output (plugged / unplugged); decide connection fix vs D1 external 6–7.4 V ≥ 5 A regulator.
- [x] Rerun `pixi run check --motion` with the loggers (`~/jetank_checks/mon/ina_log.py`, OLED `~/servo_status`); all five must stay ≥ 6.0 V through the gripper test.
- [x] Verify on hardware the gripper open limit 0.035 m (committed 2026-12-20, untested: `ros2_control.xacro`, `jetank.srdf`, `grasp_poses.yaml`, `grasp_server.py`, `robot_check.py`).
- [ ] Optional: driver and `check` fall back to a READ when PING gets no reply, reporting "low voltage / ERR 0x01" instead of "missing".

**Finding 2026-12-23 — the gripper servo's big fast stroke kills the rail.**
- Gripper travel measured by hand (torque off): closed 191–193, open 462–463 ticks. Commands (202 closed, 408 = 0.035 m open) stay 10 / 55 ticks inside, so the end stops are **not** the cause.
- `servo_probe --soak --ids 4` (gripper alone powered): ±30-tick moves pass (6.5 V steady, `servo-soak-20261223-194535.json`); with `--gripper-delta 70` the 70-tick opening stroke passed but the **140-tick closing stroke (343 → 203) killed the rail for all five servos within ~1 s** (`servo-soak-20261223-202912.json`, "lost reply from servo 4"). Last sample before: 6.5 V, so a sudden collapse, not a sag.
- With only one servo powered the 5 A buck should not be overloaded → suspects: faulty gripper servo / cable (surge or short on a fast stroke), or a rail weak enough that one servo's start-up surge trips it. All three `check --motion` dropouts (12-20 ×2, 12-23) were full-speed gripper strokes of ~200 ticks.
- Decisive hardware test (open): swap the gripper servo with another servo (or a spare) and repeat the 140-tick stroke.

**Plan — option 2: limit the gripper's goal speed (software workaround).** Goal speed 0 (= full speed) is what every servo has today (regs 46–47 read 0). Register addresses 44–45 goal time and 46–47 goal speed are from memory (robustness plan F3.0 / D16), so step 1 verifies them before the driver relies on them. RAM registers only; nothing is written to EEPROM.
1. **Verify + measure (tool, gripper alone):** add `--goal-speed N` to `servo_probe.py` torque modes: after torque-on write goal time 0 (44–45) and goal speed N (46–47, big-endian) to the selected ids, read them back. Run the 140-tick stroke (`--soak 70 --ids 4 --gripper-delta 70`, jaw at ~273) at N = 100, then 200, 300. Pass: the stroke visibly takes longer (position log at 1 Hz shows intermediate positions) **and** the rail survives. Gives the unit (ticks/s) and the fastest safe N.
2. **Driver:** new per-joint xacro param `goal_speed` (0 / absent = unchanged), set on `gripper_left_joint` only, value from step 1 with margin. `FeetechBus::write_goal_speed(id, ticks_per_s)`; `JetankSerialHardware` writes it once after torque enable in `on_activate` (the RAM value is lost on a servo power cycle, so it must be written at every activation). One gtest for the param parse (0 = off) and the big-endian byte order.
3. **Verify:** `pixi run check --motion` with the loggers: the gripper close/open passes and all five servos stay ≥ 6.0 V afterwards. Rollback: remove the xacro param (driver then writes nothing).
4. If step 1 shows the rail still dies even at a slow speed → stop: the gripper servo / cable is faulty, replace it (no software fix).

**Result 2026-12-25 — SOLVED by the gripper goal-speed limit.** Step 1: regs 44–47 verified by read-back; the 140-tick stroke passed at goal speed 100 / 200 / 300 (≈100 ticks/s at 100), rail steady 6.5 V. Step 2: driver param `goal_speed` = 200 on `gripper_left_joint`, written before torque-on in `on_activate` (read-back failure aborts activation). Step 3: `check --motion` (check-20261225-084225.json): arm 6/6 PASS, gripper 0.00 m and 0.035 m PASS, no servo silence/fault; all five still 6.4–6.6 V two hours later. Control run 11:34 (goal speed 0, same 140-tick close 414 → 276): rail died again ("lost reply from servo 4", `servo-soak-20261225-113426.json`) → cause confirmed: the full-speed gripper stroke. Still open: the power-cycle lottery (rail sometimes comes up at ~4 V or off) — meter the board when it is opened.

| Step | Action (user) | Result / decision |
|------|---------------|-------------------|
| F0.1 | Baseline: `pixi run check --no-ros` | Note row 0.5 (pack V) and row 2.5 per servo |
| F0.2 | Before touching anything: meter on servo VCC–GND at the board connector with the cable plugged, then with the cable unplugged at the board | About 0 V in both = rail off (supply side). Low plugged but normal unplugged = a servo or cable loads the rail (F0.6). ≥ 6 V = supply fine, look at the cable and servo side |
| F0.3 | Soft power cycle: `sudo poweroff`, wait for the LED, main switch off and on, wait 10 s, `pixi run check --no-ros` | Servos back at ≥ 6.0 V → Verify. Still silent → F0.6 |
| F0.6 | Chain isolation: connect servo 1 alone, then add servos 2, 3, 4, 5 one at a time with `pixi run check --no-ros` after each. Change connectors only with the servo cable unplugged at the board | The servo or cable that makes the others drop is the fault |
| F0.5 | Fix or replace the supply: repair the cable or connector found above, or (decision D1) an external 6–7.4 V ≥ 5 A regulator for the servo rail | Rail ≥ 6.0 V with all five servos connected |

- **Verify (it works):** row 2.5 PASS for all five servos, and they stay up through one `pixi run check --motion` run.
- **Rollback:** none (no software change). Write what was found in the execution log.
- **User needed:** yes (meter, hardware). The root-cause work is in the follow-up plan.

---

### F1 — Launch and lint blockers (B2, B4, B21) — no hardware

Done — see Implementation log 2026-11-28: F1.1 and F1.2 (B2 and B4 PASS, `start_detector` argument), F1.4 (xmllint skipped offline), F1.5 (`tools/servo_probe.py`), F1.6 (web Origin and content-type check).

---

### F2 — Base driver: clean stop, zero means zero, minimum duty (B10, B11, B14 code)

F2.1a, F2.1b, F2.2 and F2.3 are done, with review fixes — see Implementation log 2026-11-28. The node publishes the applied per-track duty on `/robot_controller/applied_duty`. Open: F2.4 in its minimal form.

| Item | Files | Change |
|------|-------|--------|
| F2.4 | `jetank_ros_main/tools/robot_check.py` (and `tools/robot_check_ros.py` if the applied duty is read there) | The checker must not fail on a calibrated robot. Today it has `TRACK_WIDTH, MAX_LIN, MAX_ANG = 0.11, 1.0, 2.0` hard-coded (`robot_check.py:87`), computes the expected duty from them (`:728-732`), judges row 5a.5 on fixed `> 0.3 m` / `> 1.0 rad` (`:796-802`) and spin strength on the velocity fraction (`:813-820`). Make rows 5a.2, 5a.5 and spin-strength use the node's reported applied duty or the values in `motor_params.yaml`, so they pass with the F4 values. Own commit |

- **Verify (it works):** `pixi run check --motion` (user at tty, tracks off the ground): base rows 5a.2, 5a.3 and 5a.5 PASS with today's `motor_params.yaml`, and again after F4.
- **Rollback:** `git revert` the commit in jetank_ros_main.
- **User needed:** tty for the motion run. **Needs servos:** no (decline the arm prompts while the servos are down; the track test still runs).

The rest of F2.4 is in the follow-up plan.

---

### F3 — Gripper works (B12, B13) — needs F0

F3.2, F3.3 and F3.6 (loss detection with a fault latch and supervisor, tracking stall relief, rail telemetry) and the F3.7 experiment are done — see Implementation log 2026-11-28. The supervisor is started from `moveit_bringup` when `hardware:=serial`. F3.7 result: `name='controller_manager'` in `moveit_bringup.launch.py` causes the collapsed action names, so on hardware the gripper action stays `/controller_manager/gripper_cmd`. Open: the gripper calibration.

| Item | Files | Change |
|------|-------|--------|
| F3.1 | — (measurement, user at tty) | Torque off: move the jaw by hand to both stops and read servo 4's tick with `python3 src/jetank_ros_main/tools/servo_probe.py --watch`. Record the closed-stop tick and the open-stop tick (2026-06-28 values: 202 and 437) |
| F3.4 | `jetank_motor_control/config/ros2_control.xacro` (gripper_left_joint) | `offset` = closed-stop tick + 3; `ticks_per_rad` = (open-stop tick − 8 − offset) / 0.04. So 0.0 m and 0.04 m both sit just inside the stops and no consumer value changes (`grasp_poses.yaml` 0.04, mission 0.04, the check 0.04) |
| F3.5 | `jetank_motor_control/config/controllers/gripper_controller.yaml` only | `stall_velocity_threshold` = 1.5 × 50 / ticks-per-metre from F3.4 (about 0.013 with today's 5875), `stall_timeout` 1.0, `goal_tolerance` 0.002. This is the hardware file; the `gripper_controller:` section of `config/jetank_controllers.yaml` (sim) is left unchanged |

- **Verify (it works):** `pixi run check --motion` → rows 4.2 "gripper to 0.00 m" and "gripper to 0.04 m" PASS; closing on a rolled sock returns.
- **Rollback:** `git revert` in jetank_motor_control. The old calibration (offset 202, 5875 ticks/m, stall 0.0001 / 10 s, tolerance 0.005) is in git history and in the 2026-06-28 log below.
- **User needed:** yes (tty, measurement). **Needs servos:** yes.

---

### F4 — Simple base calibration on the floor (B9, B14) — user-run

> **Superseded for execution by `plans/f4-base-calibration-plan.md` (2026-12-18, automated precise F4).** The text below is kept for history.

Needs F2.4 and a charged pack (≥ 11.4 V at rest). Tracks on the floor, 2 m of clear space, tape marks, tape measure, stopwatch. The user is at a terminal next to the robot.

**Start the node** on the private domain, inside tmux, with the duty capped from the first run: `ROS_DOMAIN_ID=87 pixi run ros2 run jetank_motor_control robot_controller --ros-args --params-file src/jetank_motor_control/config/motor_params.yaml -p max_duty:=0.7`. For the spin steps add `-p max_angular_velocity:=20.0` (the node clamps `angular.z` to `max_angular_velocity` 2.0 = 11 % duty today; with the default scale duty = z × 0.055, so z = 9 is about 50 %).

**Command it** from a second terminal with self-ending bursts, each followed by a zero Twist: `ROS_DOMAIN_ID=87 pixi run ros2 topic pub --times 20 -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.4}}"`, then `ROS_DOMAIN_ID=87 pixi run ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`. The first run at each new duty uses `--times 10`. With the default scale a straight command x is the duty (0.4 = 40 %).

| Step | Measure | Result |
|------|---------|--------|
| F4.1 | Start duty, straight: from rest raise `linear.x` in steps of 5 % duty until the robot drives | start duty straight |
| F4.2 | Start duty, spin: from rest raise `angular.z` so the duty rises 5 % per step until the robot turns in place | start duty spin |
| F4.3 | Straight speed at two duties above the start duty (for example 45 % and 65 %): distance between tape marks over stopwatch time | Line through the two points → `duty_intercept_straight` (where the line crosses zero speed) and `max_linear_velocity` (speed of the line at 100 % duty) |
| F4.6 | Spin rate at two duties above the spin start duty: turns counted against a floor mark over stopwatch time. Spin line: w_real = k_s × (d − i_spin), d = the per-track duty | `duty_intercept_spin` = i_spin; w100 = k_s × (1 − i_spin); `track_width` = 2 × `max_linear_velocity` (from F4.3) / w100; `max_angular_velocity` = k_s × (`max_duty` − i_spin) |
| F4.8 | Write to `src/jetank_motor_control/config/motor_params.yaml`: both intercepts, `max_linear_velocity`, `track_width`, `max_angular_velocity`, `max_duty` 0.7 (D4). Only if the robot does not start from rest with these values: `breakaway_duty_straight` / `breakaway_duty_spin` = the start duties of F4.1 / F4.2, with `breakaway_ms` 150 | Commands are now roughly real m/s and rad/s |
| F4.9 | Test phases 5b.1 and 5b.2: 0.5 m forward and a 90° turn | Roughly right (within about 25 %) |

- **Verify (it works):** `pixi run check --motion` (tracks off the ground) → base rows PASS; on the floor the robot drives straight and turns in place from the web UI (checked in F5); 0.5 m and 90° are roughly right (within about 25 %). Write the numbers and the pack voltage in the log, including the lowest speed and spin rate at which the robot kept moving (F8 and F11 use them as minimum speeds).
- **Rollback:** `git checkout -- config/motor_params.yaml` in jetank_motor_control (or revert the commit); the defaults `max_linear_velocity: 1.0`, `max_angular_velocity: 2.0` and zero intercepts restore today's behaviour.
- **User needed:** yes (floor). **Needs servos:** no.

The precise calibration method and its go / no-go gate are in the follow-up plan.

---

### F5 — Bring-up launch, web drive and Grab (B17, B18 part)

Today no single launch gives "web UI + base + arm on real servos + grasp server"; the web Grab button answers 503 without `grasp_server`. `unified.launch.py` is not edited. Web teleop publishes `/cmd_vel` directly, as today.

| Item | Package | Files | Change |
|------|---------|-------|--------|
| F5.1 | jetank_ros_main | new `launch/robot_hw.launch.py` | `unified` with `hardware:=serial`, `enable_moveit:=true`, `enable_perception:=false`, `enable_web_control:=true`, `enable_navigation:=false` + `grasp_server` with `grasp_poses.yaml`, `use_sim_time:=false`, `gripper_action:=/controller_manager/gripper_cmd`. Arguments: `hardware` (default `serial`; `mock` for dry runs and for F7 / F8), `enable_lidar`, `enable_imu` |
| F5.2 | jetank_web_control | `launch/web_control.launch.py` | New argument `map_name` (default `jetank_map`) → node parameter `sim_map_name` when `sim:=false`, so the real robot saves `~/maps/jetank_map.yaml` instead of `sim_map` |
| F5.3 | jetank_motor_control, jetank_web_control | `src/motor/robot_controller.cpp`, new `include/jetank_motor_control/ina219.hpp`, `test/test_ina219.cpp`, `package.xml`/`CMakeLists.txt` (`sensor_msgs`); `jetank_web_control/web_control_node.py`, `static/app.js`, `static/index.html` | **Battery readout in the web UI (user request 2026-11-28).** `robot_controller` (already on I2C bus 7) reads the INA219 at 0x41 once per second: bus voltage reg 0x02 (>>3 × 4 mV) and shunt reg 0x01 (× 10 µV) with a single combined read per register on its own file descriptor, median of a few samples, never writing the INA219 config. A value outside 6–13.5 V or a read error is published as unknown (NaN), never as low. Publishes `sensor_msgs/BatteryState` on `/battery_state` (`voltage`, `present`; current/percentage NaN). The web node subscribes and shows the pack voltage in the status bar, coloured as a display only: green ≥ 11.4 V, amber 10.5–11.4 V, red < 10.5 V, grey when unknown. **No automatic stop** — the battery stop policy is in the follow-up plan |
| F5.5 | workspace | `pixi.toml` (backup of `pixi.toml` and `pixi.lock` first) | Tasks `robot` = `ros2 launch jetank_ros_main robot_hw.launch.py`, `robot-mock` = the same with `hardware:=mock`, `pick` = `ros2 launch jetank_ros_main mobile_grasp_hw.launch.py start_detector:=false` |

Web arm control stays the Grab button (`/grasp_object`), decided D5. On hardware web teleop and Nav2 both publish `/cmd_vel` (test 12.5): do not use the joystick while Nav2 drives.

- **Verify (mock; the servos are mocked but the tracks are live, so off the ground; user at tty):** `pixi run robot-mock` → three controllers active; `curl -s -o /dev/null -w '%{http_code}' -X POST -H 'Content-Type: application/json' localhost:8080/grab` → 200 and the mock arm runs the preset grasp.
- **Verify battery readout:** `pixi run check --no-ros` row 0.5 and `ros2 topic echo --once /battery_state` agree within 0.05 V; the web status bar shows the same value; gtest `test_ina219` (decode, out-of-range → NaN) passes.
- **Verify (it works) = definition of done 2 (floor, F0 and F3 passed):** `pixi run robot` in tmux, open `http://<jetson-ip>:8080`: the joystick drives and turns the base, releasing it stops the base (13.3), and Grab moves the real arm (13.6).
- **Rollback:** delete `robot_hw.launch.py`, `git revert` the commits, restore `pixi.toml` from the backup.
- **User needed:** for the verify. **Needs servos:** only for Grab on the real arm.

The web Stop button, the arbitration between teleop and Nav2, the grasp cancel and the automatic battery stop are in the follow-up plan.

---

### F6 — Camera start, detector input, detector runs (B3, B15, B16, B20)

| Item | Package | Files | Change |
|------|---------|-------|--------|
| F6.1 | jetank_ros_main | new `tools/camera_sys.sh` | Starts the camera with the same command `robot_check.py` uses (`source /opt/ros/humble/setup.bash && source install_sys/setup.bash`, `ros2 launch jetank_perception stereo_camera.launch.py namespace:=stereo_camera publish_camera_transforms:=false`, extra arguments passed through), from a clean environment (`env -i` with `HOME`, `USER`, `PATH=/usr/bin:/bin`, `ROS_DOMAIN_ID` default 42, `RMW_IMPLEMENTATION`), because a pixi task hands down pixi's library and Python paths. `--build` runs the `build_sys` / `install_sys` colcon command the same clean way |
| F6.2 | workspace | `pixi.toml` (backup of `pixi.toml` and `pixi.lock` first) | Task `camera` = `bash src/jetank_ros_main/tools/camera_sys.sh`; point `stereo-camera` at the same script (the pixi camera cannot work). Task `detector` = `ros2 launch jetank_ros_main detector_hw.launch.py` in the `detect` environment. Compare versions first and change nothing unless needed: `pixi list` (default) versus `pixi list -e detect` for `ros-humble-rclpy`, the message packages, `-cv-bridge`, `python`, `numpy`, `opencv`. Only if rclpy or the message versions differ: change the solve group (`detect = { features = ["detect"], solve-group = "robot" }`) or pin the packages in the feature; afterwards `pixi run check` in the default env must still show 3a.2 "3 active", else restore both backups |
| F6.3 | jetank_detection | `jetank_detection/sock_detector_node.py`, `launch/detect.launch.py`, `test/test_logic.py` | New detector parameter `input_compressed` (default `false`, so sim is unchanged): subscribe `<input_image_topic>/compressed` as `CompressedImage` and decode to BGR. The input is the raw-left compressed stream (D6) |
| F6.5 | jetank_ros_main | new `launch/detector_hw.launch.py`; `launch/mobile_grasp_hw.launch.py` | One definition of the hardware detector, used by the `detector` task and by `mobile_grasp_hw` (when `start_detector:=true`): the scoped `detections_topic` / `debug_image_topic` from the topic contract, `input_image_topic`, `input_compressed:=true`, `model_path_real` (default `~/models/sock_real.pt`), `confidence` (default 0.5), `continuous:=true`, and `autostart` (default `true`: poll, configure, activate) |
| F6.7 | — (measurement, no motion) | — | `pixi run -e detect python -c "import torch; print(torch.__version__, torch.cuda.is_available())"`, then one measurement with the camera running: does the detector infer at ≥ 2 Hz (GPU or CPU)? |

**Decision D7 after F6.7.** ≥ 2 Hz → stay in the pixi `detect` env. Slower → run the detector under system ROS like the camera (`install_sys` already contains `jetank_detection`): a `detector_sys.sh` next to `camera_sys.sh` replaces the `detector` task.

- **Verify (it works):** `pixi run camera` works from a pixi task (`CSI sensors open`); `pixi run detector -- model_path_real:=/tmp/yolo11n.pt` (stock model, passed explicitly; never a placeholder file at `~/models/sock_real.pt`) → the node reaches `active` by itself and publishes `/detections/socks`.
- **Rollback:** restore `pixi.toml` and `pixi.lock` from the backups and run `pixi install`; `git revert` in jetank_detection and jetank_ros_main; `input_compressed:=false` restores the raw path.
- **User needed:** no. **Needs servos:** no.

---

### F7 — Map a room (test phase 11) — user-run

Needs F4 and F5 (the base drives and turns from the web UI; `map_name` exists) and a charged pack. It runs with the servos mocked, so F0 is not needed. Decided on 2026-06-08: mapping is teleop-only and navigation uses the saved map only.

| Step | Action | Pass |
|------|--------|------|
| F7.0 | Fold the arm to its rest pose and strap it (and the camera tilt) clear of the lidar; with `hardware:=mock` they are limp. Quick look at test 10.5 | No close returns from the arm, camera or cables in the scan |
| F7.2 | `pixi run robot-mock` in tmux (lidar on: `enable_lidar:=true`). In the web UI press Start mapping (it launches `slam.launch.py`; base and lidar are already up) and drive slowly round the room with the joystick | Tests 11.2 / 11.3: the walls appear, no smeared double walls |
| F7.3 | Press Save map | `~/maps/jetank_map.yaml` + `.pgm` exist and show the room |

Never run `pixi run slam` next to the web mapping (the web button kills any other `async_slam_toolbox_node`).

- **Verify (it works):** `~/maps/jetank_map.yaml` and `.pgm` exist, are newer than the session start, and show the room.
- **Only if the map smears:** the hardware slam file, the lidar mask and the slam values, and after that the gyro-fused odometry (F7b) — see the follow-up plan.
- **Rollback:** delete the map files.
- **User needed:** yes (drive). **Needs servos:** no.

---

### F8 — Nav2 reaches a goal on the saved map (test phase 12) — user-run

Needs F7 and a charged pack. Servos mocked and the arm strapped, as in F7.

Start: `pixi run robot-mock` in tmux, then in the web UI press Start navigation (it launches `nav2_bringup.launch.py map:=~/maps/jetank_map.yaml` and seeds the initial pose from the node parameters, default 0, 0, 0 — so start the robot where the mapping started). Send a goal 1–2 m away.

- **Verify (it works) = definition of done 3:** the robot arrives near the goal (within the configured 0.25 m tolerance) on two of three tries.
- **Only if it does not drive or turn:** create `jetank_navigation/config/nav2/nav2_params_hw.yaml` as a copy of `nav2_params.yaml` with the minimum speeds from F4 in `min_speed_xy` and `min_speed_theta`, and `max_vel_x` / `max_vel_theta` no higher than the measured speeds at `max_duty` (today: `max_vel_x` 0.3, `max_vel_theta` 1.0, both minimum speeds 0.0). The web button starts Nav2 with the shared file (`web_control_node.py:1129`), so to use the hardware file start Nav2 from a terminal instead: `pixi run ros2 launch jetank_navigation nav2_bringup.launch.py map:=$HOME/maps/jetank_map.yaml params_file:=$PWD/src/jetank_navigation/config/nav2/nav2_params_hw.yaml` (the `params_file` argument already exists) and set the initial pose as in test 12.2. The shared `nav2_params.yaml` stays untouched.
- **Only if it loses localisation:** the AMCL alpha step (raise `alpha1` only), in the same hardware file.
- **Rollback:** `git revert` in jetank_navigation; starting Nav2 without `params_file` restores the shared values.
- **User needed:** yes (drive). **Needs servos:** no.

The full hardware parameter set, the rotation shim, the costmap values and the acceptance with taped marks are in the follow-up plan.

---

### F9 / F10 — Sock dataset and `sock_real.pt` (B5) — user-run

Decided earlier: YOLO11n, single class `sock`, a separate real model, capture and label with the web UI, never train in the pixi env.

| Step | Where | Action | Pass |
|------|-------|--------|------|
| F9.1 | Jetson | `pixi run camera` + `pixi run robot-mock` in tmux (servos mocked, tracks live). Press Capture in the web UI (test 13.5) for about 300 images, about 20 % of them without a sock. Vary floor, sock colour and shape, lighting, distance 0.2–1.5 m; camera tilt as it will be during the pick (F11) | JPEGs in `~/datasets/detection` |
| F9.2 | Jetson | Label in the web Annotate tab (auto-boxes miss white socks: draw those by hand); save empty labels for the negatives | Every kept image has a `.txt` |
| F9.5 | Jetson → desktop | Copy the raw dataset to the desktop: `rsync -a --exclude yolo ~/datasets/detection <desktop>:jetank-backup/`. Keep the desktop copy | File counts match on both sides |
| F10.1 | Desktop with the RTX 3080, venv `~/.venvs/jetank-train` | Run `prepare_dataset.py` on the desktop copy, not on the Jetson (it symlinks absolute paths, `:63`, and writes an absolute `path:` into `data.yaml`, `:112`): `python src/jetank_detection/scripts/prepare_dataset.py --src <copy>/detection --out <copy>/detection/yolo --val-frac 0.2 --names sock`. Then train: `yolo detect train model=yolo11n.pt data=data.yaml epochs=100 imgsz=640 batch=16 hsv_s=0.5 degrees=15 flipud=0.3` | Training finishes |
| F10.3 | Jetson | `mkdir -p ~/models`, copy `best.pt` to `~/models/sock_real.pt` | `pixi run check --no-ros` → 14.2 PASS |
| F10.4 | Jetson, no motion | `pixi run camera`, `pixi run detector` (it configures and activates itself, F6.5); enable the web Detections overlay | The detector boxes a real sock at 0.3–1.5 m |

- **Verify (it works):** check row 14.2 PASS; live: the detector boxes a real sock in the web Detections overlay at 0.3–1.5 m.
- **If 3D positions are off in F11:** see the follow-up plan (F9.0, raw versus rectified image).
- **Rollback:** remove `~/models/sock_real.pt` (the detector then idles with a warning). The dataset is data only.
- **User needed:** yes (capture, label, desktop). **Needs servos:** no.

---

### F11 — Pick works on hardware (test phases 6.5–8) — needs F0, F3, F4, F5, F10

Three tmux windows: `pixi run camera`, `pixi run detector`, `pixi run pick` (the F5.5 task: `mobile_grasp_hw.launch.py start_detector:=false`; its autostart still configures and activates `/sock_detector`).

| Item | Package | Files | Change |
|------|---------|-------|--------|
| F11.2 | jetank_manipulation | new `config/mobile_grasp_hw.yaml` | The hardware tuning values in one place: `arm_reach`, `approach_standoff`, `max_lin`, `max_ang`, `heading_tol`, `close_width`. Start from today's defaults; `max_lin` / `max_ang` must be above the minimum speeds from F4 |
| F11.3 | jetank_ros_main | `launch/mobile_grasp_hw.launch.py` | Load F11.2's file |

Run test phases 7.2–7.5, then 8.1. Known levers:

- `close_width`: about half the sock thickness if the sock slips.
- `approach_standoff` (and `center_tol_frac`) for sideways misses; end the approach within 1.5 m of the sock for reliable segmentation.
- Camera tilt (servo 5): find one fixed tilt that sees both 1.5 m and the grasp spot, and use it in F9.1 too.
- Reach pose versus floor: if the gripper presses on the floor, lower the reach by a few degrees in `jetank_moveit_config/config/jetank.srdf` (`grasp_reach`), its own commit.
- The approach oscillates around the heading: widen `heading_tol` in F11.2.
- Power: check `tegrastats`; switch to the 25 W mode if the detector or planner starves (test 15.4, D11).

- **Verify (it works):** a full pick (8.1) lifts a real sock in at least 2 of 3 tries.
- **Rollback:** `git revert` per repository.
- **User needed:** yes (tty, next to the robot). **Needs servos:** yes.

The held check, its calibration and the 10-trial acceptance block are in the follow-up plan.

---

### F12 — Mission works: navigate → search → pick → deposit (B6) — needs F8 and F11

The drop of definition of done 4 exists only in `jetank_mission` (DEPOSIT = navigate to the second map click, open the gripper; decided 2026-06-08). The package is listed in `jetank_ros_main/jetank.repos` (`git@github.com:kvgork/jetank_mission.git`) and was never cloned into this workspace. Decided D10: clone it and reuse its `launch/web_mission_hw.launch.py`.

| Step | Action | Pass |
|------|--------|------|
| F12.1 | `git clone git@github.com:kvgork/jetank_mission.git src/jetank_mission` (user's network and key; do **not** run `vcs import` over the whole `.repos` file — it would touch the other repositories' branches). Branch `fix/real-robot-bringup-2026-11`. `pixi run build` | Package present; build → 11 packages |
| F12.2 | Minimal audit of `launch/web_mission_hw.launch.py` so it starts on hardware, fixed in that repository: camera off in pixi (B4 class), `hardware:=serial`, gripper action `/controller_manager/gripper_cmd`, the detector as its own process (`pixi run detector`), `use_sim_time:=false`, bridge topics as in `mobile_grasp_hw` | `--show-args` works; a dry run with `hardware:=mock` (tracks off the ground) reaches "Managed nodes are active" |
| F12.4 | User, next to the robot: set the deposit point (second click) and send a fetch from the web UI | NAVIGATE → SEARCH → PICK → DEPOSIT completes with a real sock |

- **Verify (it works) = definition of done 4:** one complete NAVIGATE → SEARCH → PICK → DEPOSIT with a real sock.
- **Bound and fallback:** at most two working sessions and about 200 changed lines in `jetank_mission`. If the clone fails, the hardware launch needs a structural rewrite or the cap is exceeded: a minimal drop instead — a `release` service on `mobile_grasp_coordinator` that opens the gripper at the current pose — and remove `<exec_depend>jetank_mission</exec_depend>` from `jetank_web_control/package.xml`.
- **Rollback:** remove `src/jetank_mission` and rebuild; the web UI then reports `mission_unavailable` as today.
- **User needed:** yes. **Needs servos:** yes.

The fixes for the known mission defects and the 5-mission acceptance block are in the follow-up plan.

---

### F13 — IMU frame (B7)

Moved to the follow-up plan: check row 9.4 is a WARN, not a FAIL. Since 2026-12-06 `robot_controller` consumes `/imu/data_raw` for odometry yaw (gravity projection, so the wrong URDF `imu_link` orientation does not matter for it).

---

### F14 — Merge and push

State today: four repositories sit on the unmerged `feature/sim2real-hardware-bringup` (jetank_ros_main is 20 commits ahead of `main`), every changed repository gets `fix/real-robot-bringup-2026-11` (D9), and `jetank.repos` pins `main` — so a fresh clone would get none of this work until it is merged.

| Step | Action | Pass |
|------|--------|------|
| F14.1 | Sim smoke run on the workstation (linux-64, `-e dev`), on a ROS domain other than the robot's: pull the fix branches, `pixi install`, `pixi run -e dev gazebo` and one sim pick (`sim_demo` / `mobile_grasp.launch.py`) | The sim starts and one sim pick runs |
| F14.2 | Per repository, user reviews: merge `fix/real-robot-bringup-2026-11` into its base branch, then that into `main` (D14), push | `git status` clean, `git log origin/main` contains the phase commits |
| F14.3 | `jetank.repos`: confirm every entry (including `jetank_mission`) points at a branch that contains the work | Entries confirmed |

- **Verify (it works):** the sim smoke run passes and `origin/main` of every changed repository contains the work.
- **Rollback:** before F14.2 nothing is merged; after it, `git revert -m 1 <merge>` per repository.
- **User needed:** yes (workstation, review).

The 5-versus-5 sim comparison with its asserts and the documentation corrections are in the follow-up plan.

---

### What gets each definition-of-done item to green

| Done item | Phases that must pass |
|-----------|-----------------------|
| 1. `check --motion` on the real servos: 0 FAIL | F0 (2.5), F2.4 (base rows with calibrated values), F3 (4.2), F4 (base rows), F10.3 (14.2); already done: F-1 (5.0), F1 (B2, B4), F2.1–F2.3 (5a.3) |
| 2. Web drives and turns the base, Grab moves the arm | F0, F3, F4, F5 — closed by the `web-drive-verify` unit |
| 3. SLAM map + Nav2 reaches a goal | F4, F5, F7, F8 (no F0: `hardware:=mock`) |
| 4. Sock pick mission end to end | all of the above + F6, F9 / F10, F11, F12 |
| Whole request, not a done item | F14 (sim smoke run, merge, push) |

WARNs that remain after this plan (B3, IMU gravity axis 9.4) are handled in the follow-up plan.

### Decisions

Refinement round 1 (2026-11-28, user): D2 **ERROR**, D5 **Grab only**,
D9 **new branch `fix/real-robot-bringup-2026-11` per repository**, D10 **clone
`jetank_mission`** (remote reachable, checked 2026-11-28). Other rows keep the
default shown, which the user did not change.

Refinement round 2 (2026-11-28, user, after the specialist panel): apply all
blocker fixes; the two live safety bugs become phase F-1, executed first; D13,
D14, D15, D17, D19, D20, D22 decided as below; battery policy decided (D18, D21).

| # | Decision | Status / default |
|---|----------|----------------------------|
| D1 | If F0 finds a board fault: external regulator for the servo rail, or repair/replace the board | decide after F0.5 / F0.8 |
| D2 | `read()` returns ERROR after 1 s of total servo silence (controllers stop) versus warn only | **decided: ERROR** |
| D3 | Write a torque limit to the gripper servo, and its value | Superseded 2026-11-28: the SCS15 has no RAM torque limit (register 48 is the EEPROM lock). Replaced by software stall relief (F3.3); the EEPROM option is D16. — moved to follow-up plan |
| D4 | `max_duty` cap for the tracks | 0.7 |
| D5 | Is Grab enough as "move the arm from the web UI", or add named-pose and gripper buttons | **decided: Grab only** |
| D6 | Detector input: compressed raw-left (planned), compressed rectified-left, or raw via a camera launch argument | raw-left compressed unless the F9.0 gate measures > 3 px offset, then rectified-left compressed for both the web stream and the detector — this plan uses raw-left compressed; the F9.0 gate moved to follow-up plan |
| D7 | Detector runtime: pixi `detect` env on CPU or GPU, or system ROS with JetPack torch | measure in F6.7, then decide |
| D8 | Fix the IMU frame in the URDF now (touches the camera/IMU part of the model) or leave the WARN | Changed: the IMU rotation is a real phase (F13), prepared by the agent and reviewed by the user before commit. — moved to follow-up plan |
| D9 | Branch for the fix work | **decided: new `fix/real-robot-bringup-2026-11` in each changed repository** |
| D10 | Restore `jetank_mission` (full mission) or the minimal in-place drop | **decided: clone (remote reachable)** |
| D11 | Power mode 15 W versus 25 W for the pick stack on battery | 15 W until a measurement says otherwise |
| D12 | Battery / servo-rail telemetry node (INA219 + servo voltage) to catch the next dropout early | Settled: servo rail on `/diagnostics` (F3.6), pack voltage on `/battery_state`, `/diagnostics` and the web bar (F5.7). — moved to follow-up plan (the servo-rail part, F3.6, is implemented) |
| D13 | Acceptance: pick ≥ 7 of 10 (F11), mission ≥ 3 of 5 with clean aborts (F12) — reported as pre-registered demonstrations (protocol in F11 / F12), not as reliability figures | **decided 2026-11-28** — moved to follow-up plan |
| D14 | F14 merge target: fix branch → base branch → `main` and push, after the sim run | **decided 2026-11-28** |
| D15 | F5.6a supersedes the 2026-06-26 contract "Nav2 owns `/cmd_vel` on hardware": Nav2 moves to `/cmd_vel_nav` behind the bridge, teleop overrides approach and Nav2, web Stop requests the single e-stop latch at `robot_controller` via `/e_stop_request` (F5.6b), with neutral-before-go after release | **decided 2026-11-28** — moved to follow-up plan |
| D16 | Only if F0.8 shows the rail collapsing even with stall relief: write EEPROM max torque (16–17) on servo 4, and/or a goal speed (46–47) for all servos — addresses from memory until F3.0. If ever used: gripper goal speed ≥ 300 ticks/s, arm ≥ 1.5 × max joint velocity × ticks_per_rad, and write 0 to goal time 44–45 (from memory) | OPEN — default: not written; goal speed only after F3.0 verifies the address — moved to follow-up plan |
| D17 | Held check cannot see a single sock layer thinner than about 2 mm: accept the roughly 2 mm limit | **decided 2026-11-28** — moved to follow-up plan |
| D18 | Battery policy for untethered phases: start gate ≥ 11.4 V at rest. First two untethered sessions: **log only**, no automatic stop above 10.0 V. After that: warning at 10.5 V, soft stop at 10.2 V (raised once per Release), hard stop at 9.9 V for 5 s | **decided 2026-11-28** — moved to follow-up plan (this plan keeps only the 11.4 V start rule) |
| D19 | Go / no-go after F4 (two-tier gate in F4): try the lower PWM frequency first, then the remaining options in order — breakaway kick tuning, pulsed slow drive (new work), accept and raise Nav2 / approach limits | **decided 2026-11-28** — moved to follow-up plan |
| D20 | E-stop design: single e-stop latch at `robot_controller` (`/e_stop_request` → `/e_stop`), one bit per source. "Release needs neutral first": after a release the base stays stopped until `/cmd_vel` has been neutral — an explicit zero Twist or no message for ≥ 0.5 s | **decided 2026-11-28** — moved to follow-up plan |
| D21 | Automatic battery stop as part of the D18 policy: soft stop at 10.2 V, hard stop at 9.9 V for 5 s, none during the two log-only sessions (the Jetson keeps running; only motion stops) | **decided 2026-11-28** — moved to follow-up plan |
| D22 | Arm joint stall flag (S1–S3): warn only | **decided 2026-11-28** — moved to follow-up plan (the flag is implemented, F3.6) |

### Residual review findings

Moved to `robustness-followup-plan.md` (2026-11-28), section 12.

## Execution Shape

```yaml
execution_shape:
  mutex:
    - name: workspace-build
      rule: one colcon / `pixi run build*` / `pixi run test` at a time for the whole workspace (shared build/, install/, log/); executors take turns, the orchestrator runs the final build of each wave
    - name: robot
      # check uses domain 87; real stacks use domain 42
      rule: one `pixi run check`, hardware launch or servo_probe run at a time (one robot, port 8080, I2C bus 7, /dev/ttyTHS1); only the orchestrator or the user starts them, never two executors
  # Functional plan only (split 2026-11-28). The robustness work is in robustness-followup-plan.md and gets
  # its own shape when it starts.
  # Already done, so not units here (see "Implementation log — 2026-11-28"): F-1 code, F1.1, F1.2, F1.4, F1.5,
  #   F1.6, F2.1a, F2.1b, F2.2, F2.3, F3.2, F3.3, F3.6, F3.7, checker environment fix.
  # Cross-unit notes; each unit commits its own change separately:
  #   pixi.toml — owned by workspace-env (not in git: back up pixi.toml + pixi.lock first; every `pixi install` /
  #     pixi.toml / lock edit holds BOTH mutexes)
  #   mobile_grasp_hw.launch.py — ros-main-launch only (F6.5 and F11.3 as separate commits); it loads
  #     mobile_grasp_hw.yaml, which manipulation-hw creates in the same wave and pick-pipeline tunes later
  #   ros2_control.xacro, gripper_controller.yaml — gripper-calibration only (F3.4, F3.5 values)
  #   motor_params.yaml — base-calibration only
  #   robot_check.py / robot_check_ros.py — checker-minimal only (F2.4)
  #   nav2_params_hw.yaml — nav-config creates it only if the robot does not drive or turn with the shared
  #     parameters; nav2_bringup.launch.py already has the params_file argument and is not edited
  #   unified.launch.py — owned by nobody: it is not edited in this plan
  shared_writes:
    - src/jetank_ros_main/plans/sim2real-test-plan.md   # orchestrator only; units report results, orchestrator appends log rows
  checker_rule: >
    robot_check.py / robot_check_ros.py are edited only by the checker-minimal
    unit, in its own commit.
  git_rule: >
    Each executor commits only paths its unit owns, in that path's repository; one
    committing unit per repository per wave (units sharing a repository in a wave
    hand their commits to the orchestrator in order); the orchestrator commits
    plan-file changes after the wave joins. Nobody runs `git add -A`.
  units:
    - id: servo-power
      phase: F0
      assignee: user
      depends_on: []
      owns_files: []
    - id: checker-minimal
      phase: F2.4
      assignee: implementation-executor
      depends_on: []
      owns_files:
        - src/jetank_ros_main/tools/robot_check.py
        - src/jetank_ros_main/tools/robot_check_ros.py
    - id: ros-main-launch
      phase: [F5.1, F6.1, F6.5, F11.3]
      assignee: implementation-executor
      depends_on: []
      owns_files:
        - src/jetank_ros_main/launch/robot_hw.launch.py
        - src/jetank_ros_main/launch/detector_hw.launch.py
        - src/jetank_ros_main/tools/camera_sys.sh
        - src/jetank_ros_main/launch/mobile_grasp_hw.launch.py
    - id: web-control
      phase: F5.2
      assignee: implementation-executor
      depends_on: []
      owns_files:
        - src/jetank_web_control/launch/web_control.launch.py
    - id: detection-input
      phase: F6.3
      assignee: implementation-executor
      depends_on: []
      owns_files:
        - src/jetank_detection/jetank_detection/sock_detector_node.py
        - src/jetank_detection/launch/detect.launch.py
        - src/jetank_detection/test/test_logic.py
    - id: manipulation-hw
      phase: F11.2
      assignee: implementation-executor
      depends_on: []
      owns_files:
        - src/jetank_manipulation/config/mobile_grasp_hw.yaml
    - id: battery-readout
      phase: F5.3
      assignee: implementation-executor
      depends_on: []
      owns_files:
        - src/jetank_motor_control/src/motor/robot_controller.cpp
        - src/jetank_motor_control/include/jetank_motor_control/ina219.hpp
        - src/jetank_motor_control/test/test_ina219.cpp
        - src/jetank_motor_control/package.xml
        - src/jetank_motor_control/CMakeLists.txt
        - src/jetank_web_control/jetank_web_control/web_control_node.py
        - src/jetank_web_control/static/app.js
        - src/jetank_web_control/static/index.html
    - id: workspace-env
      # every `pixi install` / pixi.toml / pixi.lock edit holds BOTH mutexes
      phase: [F5.5, F6.2, F6.7]
      assignee: implementation-executor
      depends_on: [ros-main-launch, detection-input]
      owns_files:
        - pixi.toml
        - pixi.lock
    - id: gripper-calibration
      phase: [F3.1, F3.4, F3.5]
      assignee: user            # executor applies the measured values
      depends_on: [servo-power]
      owns_files:
        - src/jetank_motor_control/config/ros2_control.xacro
        - src/jetank_motor_control/config/controllers/gripper_controller.yaml
    - id: base-calibration
      phase: F4
      assignee: user            # executor applies the measured values
      depends_on: [checker-minimal]
      owns_files:
        - src/jetank_motor_control/config/motor_params.yaml
    - id: web-drive-verify
      phase: F5                 # F5 hardware verify, definition of done 2 (the Grab half needs gripper-calibration)
      assignee: user
      depends_on: [web-control, ros-main-launch, workspace-env, base-calibration, gripper-calibration]
      owns_files: []
    - id: sock-model
      phase: [F9, F10]
      assignee: user
      depends_on: [workspace-env, ros-main-launch, detection-input]
      # artefacts outside the workspace (not repo files): ~/datasets/detection/ on the Jetson and its desktop copy,
      # ~/models/sock_real.pt
      owns_files: []
    - id: map
      phase: F7
      assignee: user
      depends_on: [web-drive-verify]
      # artefacts outside the workspace (not repo files): ~/maps/jetank_map.yaml, ~/maps/jetank_map.pgm
      owns_files: []
    - id: nav-config
      phase: F8
      assignee: user            # executor edits, user drives
      depends_on: [map]
      # created only if the robot does not drive or turn with the shared nav2_params.yaml
      owns_files:
        - src/jetank_navigation/config/nav2/nav2_params_hw.yaml
    - id: pick-pipeline
      phase: F11
      assignee: user            # executor tunes mobile_grasp_hw.yaml (owned by manipulation-hw), user runs motion
      depends_on: [gripper-calibration, base-calibration, sock-model, manipulation-hw, web-drive-verify]
      # edited only if the reach pose presses on the floor (grasp_reach)
      owns_files:
        - src/jetank_moveit_config/config/jetank.srdf
    - id: mission
      phase: F12
      assignee: user            # clone needs the user's key; executor audits within the F12 bound
      depends_on: [pick-pipeline, nav-config]
      # stop-rule fallback only: a release service in jetank_manipulation and the exec_depend line in
      # jetank_web_control/package.xml, each through the orchestrator
      owns_files:
        - src/jetank_mission
    - id: merge
      phase: F14
      assignee: user
      depends_on: [mission]
      owns_files:
        - src/jetank_ros_main/jetank.repos
  waves:
    # wave 1: servo-power is the user's hardware work; the code units write in parallel, builds serialised by the mutex
    - [servo-power, checker-minimal, ros-main-launch, web-control, detection-input, manipulation-hw, battery-readout]
    - [workspace-env, gripper-calibration, base-calibration]          # wave 2
    - [web-drive-verify, sock-model]                                   # wave 3: definition of done 2
    - [map]                                                            # wave 4
    - [nav-config, pick-pipeline]                                      # wave 5: definition of done 3
    - [mission]                                                        # wave 6: definition of done 4
    - [merge]                                                          # wave 7
```

---

## Test execution log — 2026-06-27 (hardware bring-up session)

Arm hardware: **4× SCS15-AP + 1× SCS15-S** on `/dev/ttyTHS1` @ 1 Mbps (SCS/SCSCL:
big-endian, 0–1023, center 512). Branch `feature/sim2real-hardware-bringup`.

| Phase | Status | Notes |
|-------|--------|-------|
| 0 Pre-flight | ✅ | i2c/gpio/dialout groups, /dev/i2c-7 + /dev/ttyTHS1 present |
| 1 Static | ✅ | build, xacro 3-mode plugin (bare=safe mock), pluginlib registered |
| 2 HW presence | ✅ | PCA9685 @0x60; all 5 servos ping+read healthy ~6.5 V, err 0x00 |
| 3a Mock | ✅ | jsb + arm + gripper controllers ALL active — **CM 2.54 blocker fixed** |
| 3b minimal (raw) | ✅ | per-servo torque+move on all 5: no snap, correct dir, returned, relaxed |
| 3b full serial | ✅ | real JetankSerialHardware lifecycle: on_activate torque-all-5, real joint_states, controllers active, clean on_deactivate torque-off |
| 4 Arm via MoveIt | ✅ | 2026-06-28: arm 3-DOF (S1,S2,S3) plans+executes via RViz; S1/S3 direction fixed; gripper calibrated + user-confirmed. See 06-28 log. |
| 5 Base + odom | 🔶 | 5a partial (06-28): node up + /odom @30 Hz + odom→base_footprint TF ✓; drive checks pending |
| 6 Perception (CSI) | ⏳ | not yet run; needs system ROS2 + sock_real.pt |
| 7–8 Pipeline / pick | ⏳ | not yet run |

**Root cause fixed — CM 2.54 "joints parameter is empty":** controller_manager 2.54
loads a controller's `params_file` into the controller node where rclcpp matches
ONLY a bare `/**` wildcard key (bare name / `/<name>` / `/**/<name>` all fail).
Fix = per-controller files `jetank_motor_control/config/controllers/{arm,gripper}_controller.yaml`
under `/**`, passed via spawner `--param-file` in `moveit_bringup.launch.py`.

**Known issues:**
- Headless `ros2 action send_goal` / `ros2 topic pub` fail (`rcl context is invalid`)
  from background shells (echo/list work). Command the arm interactively (RViz).
- Calibration TODO: per-servo zero/direction; `gripper_left_joint` is prismatic
  (m) but scaled as rotary rad — needs its own mapping.

---

## Test execution log — 2026-06-28 (Phase 4 COMPLETE + camera/gripper rework)

Phase 4 (arm via MoveIt on real servos) is **done**; the three issues found on the
first real motion were fixed, committed and pushed (jetank_motor_control `910edc0`,
jetank_moveit_config `1808b2f`):

- **S1 & S3 reversed** vs RViz → `direction=-1` on S1/S3 in `ros2_control.xacro`
  (driver layer; rad↔tick write/read are inverses, so motion + reported state flip
  together). User-confirmed.
- **MoveIt execute aborted** ("Action client not connected"): this robostack
  ros2_control build collapses all controllers onto the `controller_manager` node,
  so their action servers come up at `/controller_manager/<action>` not
  `/<controller>/<action>`. Worked around by remapping move_group's arm+gripper
  action sub-interfaces in `moveit_bringup.launch.py`.
- **S5 = camera joint** (not gripper): per user, S5 removed from the MoveIt `arm`
  group (now S1,S2,S3; chain tip + EE parent_link = S4_link) and from
  `arm_controller`; no camera group; **URDF left untouched** (camera modelling is
  the user's). S5 is an uncommanded torque-held interface.
- **Gripper group couldn't plan**: `gripper_left_joint` (prismatic 0–0.04 m) was
  scaled as rotary → state ~-0.49 (out of bounds). Fixed via a metres↔ticks linear
  map in `ros2_control.xacro` (reusing offset + ticks_per_rad), **calibrated on
  hardware**: closed = tick 202 (0.0 m), open = tick 437 (0.04 m) → offset=202,
  5875 ticks/m, dir +1. User-confirmed "gripper is good".

**Operational:** launch the arm with
`ros2 launch jetank_moveit_config demo.launch.py hardware:=serial use_rviz:=false`
— NOT `moveit_bringup` alone (it has no robot_state_publisher, so RViz shows no
TF/model).

**NEXT: Phase 5 — base + open-loop odometry** (wheels OFF ground first).

---

## RESUME POINT — paused 2026-06-28 (mid Phase 5a)

**Hardware at pause:** all ROS nodes stopped; arm DE-TORQUED (limp); base idle; wheels were off the ground.

**Phase 5a progress:**
- ✅ 5a.1 motor node up — log "Open-loop odometry enabled (odom→base_footprint @ 30 Hz)"
- ✅ 5a.4 `/odom` streams @ 30 Hz; `odom→base_footprint` TF present (pose 0,0,0)
- ⏳ 5a.2 drive forward, watch all 4 wheels spin **FORWARD** (motor-sign check) — NOT YET DONE
- ⏳ 5a.3 watchdog stop (mechanism already seen: "No cmd_vel … motors stopped")
- ⏳ 5a.5 odom integrates (x↑ forward, yaw↑ on rotate)
- ⏳ 5a.6 `cmd_vel_bridge`: `/cmd_vel_manip` (TwistStamped) → Twist on `/cmd_vel`
- then **5b** (wheels ON ground): drive 0.5 m / rotate 90°, check odom drift

**To resume Phase 5a:**
1. `ros2 launch jetank_ros_main motor_controller.launch.py` — base ONLY. Do NOT also run the arm
   `demo.launch.py`: its static `odom→base_footprint` (was `world→base_footprint` before 2026-09-27) clashes with the base's `odom→base_footprint`. Use `unified.launch.py enable_moveit:=true hardware:=serial` to run arm + base together.
2. Publish `/cmd_vel` from a NON-background terminal (Claude's background `ros2 topic pub` fails
   "rcl context invalid"): `ros2 topic pub --times 30 -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.05}}"`
   (then `"{angular: {z: 0.3}}"` to rotate). Claude reads `/odom` to confirm integration.

**To resume the ARM instead:** `ros2 launch jetank_moveit_config demo.launch.py hardware:=serial use_rviz:=false`
(RSP+TF+move_group; arm group = S1/S2/S3, gripper calibrated). RViz on the desktop, domain 42.


---

## Test execution log — 2026-10-11 (whole-robot status, no motion)

Branch state: all repos at the 09-27 merges (efficiency fixes), nothing newer.
Servos mocked; no wheel or arm motion.

| Phase | Result | Measured |
|-------|--------|----------|
| 0.1–0.4 | ✅ | groups i2c/gpio/dialout; `/dev/ttyTHS1`, `/dev/ttyUSB0` (CP2102N), `/dev/i2c-1`, `/dev/i2c-7`, `/dev/video0-1`; `ttyTHS1` free |
| 0.5 | ⛔ | INA219 bus voltage raw `0x0692` → **0.84 V** |
| 0.6 | ℹ | power mode 15 W |
| 1 | ✅ | `pixi run test`: 383 tests, 0 errors, 10 failures = offline xmllint only |
| 2.1 | ✅ | bus 7: 0x3C, 0x41, 0x60 (MODE1 0x11, asleep), 0x70; bus 1: 0x68 (WHO_AM_I 0xEA) |
| 2.3–2.5 | ⛔ | raw SCS ping ×10: ID 2 10/10 (pos 522, **4.3 V**, 19 °C, err 0); IDs 1,3,4,5 0/10 |
| 3a | ✅ | mock: jsb/arm/gripper active; `/joint_states` 50 Hz; `/grasp_object` preset SUCCEEDED in 13.0 s, no gripper wait |
| 5a.1/5a.4 | ✅ | `/odom` 30.3 Hz; TF `odom→base_footprint` present; drive not tested (B1) |
| 6.1–6.4 | ✅ | camera BGRx (`Frame channels: 4`); disparity 29.7 Hz p50 19 ms; points 30.0 Hz p50 22 ms (topic_rate_probe) |
| 9.1–9.3 | 🔶 | 99.8 Hz; accel (0.19, −9.98, −1.08) |a| 10.04; gyro ≈ 0 → parser OK, mounting mismatch (B7) |
| 10.2–10.3 | ✅ | `/scan` 9.97 Hz |
| 13.1 | ✅ | HTTP 200 in 3 ms |
| 0.5 / 2.3 / 2.5 (re-check, later 10-11) | ✅ | after the servo supply was restored: pack 12.57 V; servos 1–5 ping 10/10; pos 509/522/463/437/509; 6.5–6.6 V; 16–20 °C; err 0. Servo supply had been off since between 06-28 and 09-12 (09-12 already showed ~4 V at the servos). |
| 3b.1 (10-11) | ✅ | `unified.launch.py hardware:=serial enable_moveit:=true` (camera/lidar/IMU/web off): "Activated — torque enabled on all servos"; jsb, arm, gripper controllers active |
| 3b.2 (10-11) | ✅ | joint_states match ticks exactly: S1 509→0.0153, S2 522→0.0511, S3 463→0.2506, S5 509→−0.0153 rad, gripper 437→0.040 m (centre 512, 195.6 ticks/rad, S1/S3 dir −1) |
| 3b.3 (10-11) | ✅ | ±0.1 rad per joint via `/controller_manager/follow_joint_trajectory`, all SUCCEEDED; each move lands 0.01–0.04 rad short (2–7 ticks, inside the 0.05 rad goal tolerance). Directions confirmed by eye (user). |
| 5a.2/5a.3/5a.5 DC motors (10-11) | ✅ | `motor_controller.launch.py` alone, private domain 87, tracks off the ground. Forward / backward at 0.4 m/s: left+right direction pins correct, PWM 39.8 % (ch 8/13), shunt +3.8 to +7.4 mV over idle 3.3 mV, all outputs off and current back to idle 2 s after the last command (watchdog). Spins at 2.0 rad/s: directions correct (left rev/right fwd for a left turn) but only 10.9 % duty and +1.5 mV — tracks probably did not turn (B9). Channels 0–3 keep stale duty after a stop with idle current → not wired (B10). Track directions confirmed by eye (user), including both spins. |

---

## Test execution log — 2026-11-25 (`check --motion`) and 2026-11-28 (code review, no motion)

Reports: `~/jetank_checks/check-20261125-153129.json` (motion) and
`check-20261125-193034.json` (`--no-ros`).

| Check | Result | Measured |
|-------|--------|----------|
| 0.5 / 2.5 at 15:31 | pass | pack 12.57 V; servos 1–5 5/5 pings, pos 584/541/540/437/510, 6.5–6.6 V, 13–17 °C, err 0 |
| 3b.1, 3a.2, 3a.3 | pass | serial ros2_control, 3 controllers active, `/joint_states` 50.0 Hz |
| 3b.3 | pass | S1 +0.087 / −0.066, S2 +0.087 / −0.056, S3 +0.092 / −0.077 rad for ±0.1 commanded |
| 4.2 | close pass, open FAIL | close at 0.003 m; open to 0.04 m: no result in 15 s, goal cancelled (B12; hypotheses H1–H3 in F3) |
| 5a.2 / 5a.5 | pass | forward and backward 40 % duty, +3.5 / +4.1 mV; odom 0.61 / 0.62 m; spins 11 % duty, +0.8 / +0.9 mV (WARN), odom ±3.04 rad |
| 5a.3 | 3 pass, 1 FAIL | backward: "outputs still on, current back to idle" — explained by B11 (PWM channel never cleared by `stop()`, check race) |
| 6.1 / 6.4 | pass | disparity 29.2 Hz p50 18 ms; points 30.0 Hz p50 23 ms |
| 9.2–9.4 | pass / WARN | 106 Hz, \|a\| 9.98; gravity on −Y (B7) |
| 10.3, 13.1 | pass | `/scan` 10.0 Hz; web HTTP 200 |
| B2, B4, 14.2 | FAIL | as in the blocker table |
| 2.5 at 19:30 | FAIL | 0/5 pings on all five servos; pack 12.58 V; idle shunt 0.26 mV (B19) |

2026-11-28: code read for every FAIL and for the navigation, web, detection and
manipulation paths; blockers B11–B21 added; fix phases F0–F12 written. No code
was changed and nothing was run on the robot.

## Implementation log — 2026-11-28 (F-1, F1, F2, F3 code; no motion)

Branch `fix/real-robot-bringup-2026-11` in every changed repository; nothing pushed.

| Phase | Commits | Result |
|-------|---------|--------|
| F-1 | motor_control a8500c0, ros_main 1e526c0, manipulation 7c32ffb | Code done, gtest/pytest pass. **Hardware verify (Ctrl-C, kill -9, NaN Twist) still open — user at tty.** Boot service `tools/pca9685-alloff.service` not installed (sudo, user step) |
| F1.1/F1.6 | web_control b72b2b8 | B2 PASS; Origin/content-type middleware, 8 tests |
| F1.2/F1.5 | ros_main c490733 | B4 PASS; `start_detector` arg; `tools/servo_probe.py` (25 pure tests; never run on hardware yet) |
| F1.4 | navigation efa4ada, description 1bed854, simulation 67ae22c, perception 4db5113 | xmllint skipped offline; `colcon test` 528 tests, 0 failures |
| F2.1a/F2.1b/F2.2+F2.3 | motor_control 1e88323, 8d3b167, f02079d; review fixes 473084c | Duty map + 50 Hz tick + applied_duty; independent review: 2 HIGH (max_duty fallback, alpha above max_duty), 5 MED fixed. Spin mode now also needs opposite wheel signs (refinement of contract point (2)). Kick capped at max_duty. **F2.4 not started: needs the old-checker motion run first (user at tty).** |
| F3.2/F3.3/F3.6 | motor_control 7f32731; review fixes 146e71c; moveit_config 3100257 (supervisor started when hardware:=serial) | Review: 1 HIGH fixed (TX echo accepted as reply → could write tick 14338 as goal); torque read-back, process fault latch, monotone stall relief, supervisor call timeout. 141 package tests. **F3.0/F3.1/F3.4/F3.5 and the hardware verify wait for F0.** |
| F3.7 | — (experiment on mock, domain 89) | **Confirmed:** with `name='controller_manager'` 4 nodes carry that name and only `/controller_manager/*` actions exist; without it 1 node and `/arm_controller/follow_joint_trajectory` + `/gripper_controller/gripper_cmd` come back. The node name, not a version skew, causes the collapse. Launch change stays a follow-up decision |
| checker | ros_main 1a8b22f | Rows 3a.2 / 6.4 called system ROS inside the pixi env (rclpy import fails; no `ros2 control` verb in pixi); they only passed while `~/.bashrc` sourced /opt/ros globally. Now run under `env -i`. No judging change |

`pixi run check` (read-only, mock servos) after all commits: 31 pass, 6 fail (servos 1–5: rail 4.3 V, only servo 2 answers — F0; sock model missing — F10), 2 warn (B3, 9.4). 3a.2 3 active, 6.4 30 Hz, mock grasp 13.2 s, row 5.0 outputs off after the stack stopped.

Residual from the reviews: no fake-bus test of the driver's activate/read/write ordering; the torque read-back and the fault latch are compile-verified only; supervisor switch on an UNCONFIGURED component unverified on controller_manager 2.54.

## Deferred edge-case verification (user decision 2026-11-28: function first)

Moved to `robustness-followup-plan.md` (2026-11-28).

## Servo status — 2026-11-28 15:42 (servos DOWN, work continues without them)

After a Jetson reboot (15:40; the driver board stays powered, so the servo rail was not power-cycled): `servo_probe.py --watch` → 0/5 servos answer, pack 12.59 V, shunt ≈ 0 mV (the servo rail draws nothing). Earlier the same day servo 2 answered intermittently at exactly 4.3 V — most likely back-fed through the 5 V data line, not a sagging rail. Conclusion: the servo rail is OFF (SY8286 buck, its enable, a fuse/switch, or the servo power cable). Not fixed yet; next physical step: full power-off with the main switch, then a meter on servo VCC–GND. Phases that need the servos (F0 exit, F3 hardware verify and calibration, F5 arm verify, F11, F12) wait; everything else continues.

## Implementation log — 2026-11-28 (functional wave 1, no motion)

| Item | Commit | Result |
|------|--------|--------|
| F5.3 battery readout | motor_control 3d6383b, web_control c82bbdf | `/battery_state` 12.588 V vs check row 0.5 12.59 V (agree); web badge via `GET /battery`, polled 2 s. Not yet seen in a browser |
| F5.2 map_name | web_control c82bbdf | reaches the web node through `unified` by launch-argument inheritance — confirm in F7 that the saved map is `~/maps/jetank_map` |
| F5.1 / F6.1 / F6.5 / F11.3 | ros_main 131a0a8 | `robot_hw.launch.py`, `tools/camera_sys.sh`, `detector_hw.launch.py`; `--show-args` parse OK; nothing launched |
| F6.3 | detection 978ff8a | `input_compressed` (19 tests) |
| F11.2 | manipulation 367dc07 | `mobile_grasp_hw.yaml` at today's defaults |
| F2.4 (minimal) | ros_main 1b3965b | limits from `motor_params.yaml`, readback vs applied_duty; 8 helper tests; needs a `--motion` run to exercise |
| F5.5 / F6.2 | `pixi.toml` (not in git; backup `pixi.toml.bak-2026-11-28-f5f6-tasks`) | tasks `robot`, `robot-mock`, `pick`, `camera` (= `stereo-camera`), `detector` (`-e detect`). Version compare default vs detect: rclpy 3.3.21, sensor/vision/lifecycle msgs, cv-bridge identical → no solve-group change; lock unchanged |

Full build + `colcon test`: 560 tests, 0 failures. `pixi run check` (read-only): 31 pass, 6 fail (servos 1–5 — rail off; sock model).

**2026-11-28 — one-command bring-up (user request):** `tools/bringup.sh` + pixi tasks `bringup` (real servos), `bringup -- mock`, `bringup-status`, `bringup-stop` (pixi.toml, not in git). Starts camera (system ROS), robot (`robot`/`robot-mock`) and detector (`-e detect`, skipped while `~/models/sock_real.pt` is missing) as detached processes in clean environments, logs in `~/jetank_logs/bringup-<time>/`. tmux is not installed (needs sudo), so no tmux. Tested with `-- mock`: web 200, `/battery` 12.59 V "ok", camera/joint_states/odom/scan topics present; stop leaves no processes and PCA9685 outputs off.

**2026-11-28 — base drives and turns from the web UI (Wi-Fi 192.168.1.16):**
- Web D-pad never drove on desktop (keyboard handler zeroed it every 100 ms) — fixed (web_control).
- Only the left track ran at the web default (slider 50 % → 25 % duty); the right track needs more (the 11-25 check used 40 %), and turning in place got 5.5 % duty. First-guess F4 values in `motor_params.yaml`: `duty_intercept_straight` 0.3, `duty_intercept_spin` 0.5, `max_duty` 0.8 → forward, back and turning work. Refine in F4 (measure start duties and speeds).
- Channel 0–3 drive restored as before F2.1b (last known-good pattern); whether channels 0–3 are wired is unverified — the 10-11 "not wired" note may be wrong after the rebuild.

**2026-11-28 — lidar:** mount measured (6.5 cm behind centre, bottom 2 cm above the chassis top → laser frame 12.3 cm above the floor; cable backwards, 180° yaw confirmed by walls at 33.5 cm front / 19.7 cm left). The arm base in front of the lidar returns at 8–12 cm (−15…+27°). User decision: blank robot-frame −40…+40° — `scan_sector_filter` (rplidar → `/scan_raw` → `/scan`, NaN), same in the sim (Gazebo bridge → `/scan_raw`). Consequence: no obstacle detection straight ahead within ±40°.

**2026-11-29 — robot NOT mobile (power issues).** Driving works on the bench, but the robot cannot run untethered yet. Blocks F4 floor calibration, F7 mapping, F8 Nav2, F11 approach and F12. The servo rail is also still off (F0). Work continues on stationary items: F6 detector runtime check, F9 dataset capture with the robot standing still, F10 training, F0 power diagnosis on the bench, sim runs on the workstation.

**2026-11-29 — F6.7 detector runtime (D7):** stand-in model `/tmp/yolo11n.pt`, `pixi run camera` + `pixi run -e detect detector` (domain 86): camera 30.1 Hz compressed, **detections 2.27 Hz on CPU**, latency ≈ 435 ms, detector ≈ 275 % CPU. GPU not used: the detect env's torch 2.14.0+cu130 needs a CUDA 13 driver, the Jetson has 12.6 ("NVIDIA driver too old"). Meets the ≥ 2 Hz gate barely; a Jetson torch build (CUDA 12.6) would use the GPU — decision D7 still open. Fixed on the way: `scripts/pixi-activate.sh` (not in git, backup `.bak-2026-11-29`) sourced install/setup.bash in every env, which pulled the default env's python/numpy into `-e detect` (numpy import failed); non-default envs now source only install/local_setup.bash. Log noise: ultralytics warns "'half' is deprecated" every frame.

## Implementation log — 2026-12-06 (IMU yaw odometry, SLAM loop closure + tuning, charging indicator; no motion)

Cause of the map shift during the first real mapping run: open-loop odometry (commanded twist; with the 0.3/0.5 duty intercepts real rotation differs strongly from commanded; map→odom correction jumped ~1.5 m in 4 s) **and** `link_scan_maximum_distance` 10 / `loop_search_maximum_distance` 15, which disable near-chain linking and loop closure in rooms. Plan: `plans/slam-drift-imu-yaw-plan.md` (full lane: critic ×2, 4-reviewer panel, grill review APPROVE, verification 11/11).

- **IMU yaw** (`jetank_motor_control`): new `odom_yaw.hpp`; yaw rate = (gyro − bias) · up, `up` learned from the accelerometer while stationary (chip −Y is up, ~5° tilt). Bias calibrated from a quiet 1 s window (std < 0.01 rad/s; measured noise 0.0028), EMA while still, zero-velocity hold while stationary, swap-on-accept recovery, stale (0.2 s) → commanded fallback. Params `use_imu_yaw` (true), `imu_topic`, `imu_stale_timeout`. IMU measured: 100 Hz.
- **Battery current / charge state**: `/battery_state.current` from the INA219 shunt, `power_supply_status` debounced (3 s). `ina219_charge_sign: 0` → status UNKNOWN until the plug-in test.
- **SLAM** (`slam_toolbox.yaml`, shared with sim): link 1.5 m, loop search 3 m, loop window 8 m, scan buffer 20, link match 0.2, scan window 0.7 m, distance penalty 1.0, travel 0.05 m.
- **Web**: `/battery` has `"charging"` (true/false/null); ⚡ badge shown only when true.
- Fixed on the way: pep257 docstring in `scan_sector_filter.py` (5 lint failures from 00bcf11).
- Tests: motor_control 179 (0 failures; odom_yaw 21, ina219 7), navigation 18 (0), web_control 143 (0).
- **Open (user):** restart bring-up; hardware checks 1–8 in the plan (calibration log, 90° hand rotation, staged first drive, mapping run with bag, bias stability, plug-in test, sim mapping run). Rollback: `use_imu_yaw: false`; binary copy `.agent-state/20261206-134239-slam-imu-yaw/scratch/robot_controller.pre-join`.
- Known limitation: the IMU rides the arm chain → mobile-grasp with `use_imu_yaw: false` until the follow-up (robustness plan §9).
