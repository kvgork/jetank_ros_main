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

Written 2026-11-28. Goal: every package working on the real robot. This section
plans the **fixes**; the numbered test phases 0–15 above stay the acceptance
tests and are referenced, not repeated. Blocker IDs (B1–B21) refer to the table
above.

### Definition of done

1. `pixi run check --motion` on a stack the script started itself (row R.0
   "starting it …", `args.motion` true in the JSON — answering no to "Torque the
   servos now?" silently turns the run into a mock run, `robot_check.py:849-851`)
   with: 0 FAIL, 0 WARN, the SKIP set equal to the script's not-automated list,
   and PASS on every required row: 0.5, 2.5 ×5, 3b.1, 3b.3 ×6, 4.2 ×2, 5a.2 ×4,
   5a.3 ×4, 5a.5 ×4, zero-command, 6.1, 6.4 ×2, 9.4, B2, B3, B4, 14.2. Plus
   `pixi run test` with 0 failures (no xmllint exemption after F1.4). One line
   that prints the motion flag, the FAIL and WARN counts and the status of the
   required ids from a report:

   ```bash
   jq '{motion: .args.motion, fail: .counts.FAIL, warn: .counts.WARN, rows: [.results[] | select(.id | IN("0.5","2.5","3b.1","3b.3","4.2","5a.2","5a.3","5a.5","6.1","6.4","9.4","B2","B3","B4","14.2")) | {id, name, status}]}' ~/jetank_checks/check-<time>.json
   ```

   (the keys `args.motion`, `counts`, `results[].id/name/status` exist in the
   current reports).
2. Web UI drives the base and moves the arm on the real robot.
3. SLAM map built and saved; Nav2 + AMCL reach goals on that map.
4. Sock pick: detect a real sock, approach, grasp, drop.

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
- **Motion, bench phases.** Steps marked "user at tty" need the user at a terminal (typed `yes`) with a hand on the power cut. Agents prepare and read results; they do not start motion.
- **Motion, roaming phases (F4 floor, F7, F8, F11 approach, F12).** A hand on the power cut is not possible while the robot drives away, so the stop path is, in this order: (1) the web UI Stop button — it latches the e-stop **at the motor driver** (F5.6b: `robot_controller` refuses motion while any latch bit is set, whoever publishes `/cmd_vel`, and after a release stays stopped until `/cmd_vel` has been neutral) and the web node cancels navigation, mission and grasp on the rising edge of `/e_stop` (F5.6a, F5.6c), (2) any joystick input (on hardware teleop overrides approach and Nav2 and holds them off for 2 s, F5.6a), (3) the 1 s `robot_controller` watchdog once every publisher is silent, (4) lift the robot and cut power. The same latch is raised automatically by a servo-bus fault (F3.2, through `servo_bus_supervisor`), by the battery policy (F5.7) and by the operator heartbeat (F5.6a: no browser connected for 2–3 s during an autonomous goal). Roaming phases must not start before F-1 and F5.6 are verified; F4 uses only the self-ending staircase tool or short `--times` bursts, and every manual burst ends with a zero Twist. Roaming uses `pixi run robot` / `robot-mock` + the web UI only: `pixi run slam` and `pixi run nav2` have no bridge and no Stop and are bench / sim-only. Stay within two steps of the robot.
- **Roaming stacks are local-only.** Roaming stacks run with `ROS_LOCALHOST_ONLY=1`; `camera_sys.sh` passes it (and `FASTRTPS_DEFAULT_PROFILES_FILE` if one is used) through its `env -i` whitelist. The desktop browser uses HTTP, not DDS, so the web UI keeps working; RViz on the desktop then does not see the robot during roaming.
- **Sessions survive Wi-Fi.** Start every roaming stack on the Jetson inside tmux (`tmux new -s robot`, one window per process: camera, detector, stack), never in a bare SSH shell, so a dropped connection neither kills the stack nor loses an unsaved map. Reattach with `tmux attach -t robot`.
- **Battery gate for untethered phases.** Before F4, F7, F8, F11, F12: pack ≥ 11.4 V at rest (INA219 0x41 on bus 7, row 0.5 of `pixi run check --no-ros`). Policy (decided D18 + D21): the first two untethered sessions are **log only** — no automatic stop above 10.0 V; after that: warning at 10.5 V, soft stop at 10.2 V (raised once per Release), hard stop at 9.9 V for 5 s (the 3S protection floor is about 10 V; boot spikes brown out a low pack). The pack capacity is not recorded anywhere, so there is no runtime figure yet: note pack voltage and clock time at the start and end of every untethered session in the execution log and derive minutes-per-volt after the first two sessions. During a session the pack voltage is on the web status bar and `/battery_state` (F5.7).
- **Shared machine.** One build directory, one robot, one port 8080, one I2C bus: only one `colcon`/`pixi run build*` and only one `pixi run check` or hardware launch may run at a time (see the mutex rule in the Execution Shape). `pixi run check` starts its own stack on private domain 87; real stacks (`pixi run robot`, `pick`, the camera script) run on domain 42.
- **Simulator never shares a domain with the powered robot.** The workstation sim publishes `/cmd_vel` (sim Nav2) and the real `robot_controller` would obey it; `REMOTE_SIMULATION_GUIDE.md:87-106` currently tells both sides to use 42. Run the workstation sim on another domain (43) whenever the robot is powered; the sink-side e-stop of F5.6b is the backstop. The guide is corrected in F14.4.
- **Sim regression.** Gazebo runs only on the linux-64 workstation (`-e dev`), not on the Jetson. Files that simulation also loads are either left unchanged or changed with defaults that keep today's sim behaviour; each phase states which. Sim-shared changes are re-tested on the workstation twice: an early run right after wave 5, when every code unit is in (code only, F14.0) and a confirmation in F14.1. Any sim-driven code fix made after hardware acceptance requires `pixi run check --motion` and one full pick again before F14.2.
- **Register facts.** Servo registers are marked "verified" (present in `feetech_bus.hpp` or exercised by `robot_check.py` on hardware) or "from memory" (SCSCL table recalled, not yet read back from a servo). Nothing from-memory is written to before F3.0 confirms it.
- **Servos.** Never use the hardware-test MCP servo motion tools (12-bit STS
  assumption; these are SCS15, 10-bit, big-endian, `/dev/ttyTHS1` @ 1 Mbaud).
- **Rates.** Measure large topics with
  `src/jetank_perception/scripts/topic_rate_probe.py`, not `ros2 topic hz`.
- **Each hardware phase ends** with a row in a dated execution log at the end of
  this file.

### Phase overview

| Phase | What | Packages | Needs F0 (servo power) | User physically needed |
|-------|------|----------|------------------------|------------------------|
| F-1 | Hotfix: Ctrl-C and node death leave the tracks running; a NaN command is full speed | motor_control, ros_main, manipulation | no | yes (tty, tracks off the ground) |
| F0 | Servo-bus power: dead-state measurement, power cycle, motor-rail check, stall reproduction, soak, repair | hardware, ros_main tool | — | yes (hardware, meter) |
| F1 | Launch and lint blockers B2, B4, B21; servo probe tool; web Origin check | web_control, ros_main, 4× CMake | no | no |
| F2 | Base driver: single control tick, zero means zero, minimum duty, applied-duty report (B10, B11, B14 code) | motor_control, then ros_main checker | no | re-run `check --motion` (tty) |
| F3 | Servo driver: loss detection with latched fault + supervisor, tracking stall relief, rail telemetry; gripper and arm-scale calibration (B12, B13) | motor_control | **yes** for calibration and verify | yes (tty, measurement) |
| F4 | Base calibration on the floor with the staircase tool (B9, B14) | motor_control, ros_main tool | no | yes (floor, tape measure, phone video) |
| F5 | Real-robot bring-up launch, teleop override + web Stop, e-stop latch at the motor driver with neutral-before-go, battery policy, web arm path (B17, B18 part) | ros_main, web_control, navigation, manipulation, motor_control | verify only | verify (tty, floor) |
| F6 | Camera start script, detector input and runtime (B3, B15, B16, B20) | ros_main, detection, pixi.toml | no | no |
| F7 | SLAM mapping + saved map, always `hardware:=mock` with the arm strapped (contingency F7b: gyro-fused odometry) | navigation, web_control | no | yes (drive) |
| F8 | Nav2 + AMCL on the saved map, hardware-only parameter file | navigation | no | yes (drive) |
| F9 | Real sock dataset (starts with the raw-versus-rectified gate) | web_control (use only), ros_main topics | no | yes (capture, label) |
| F10 | Train + deploy `sock_real.pt` | off-robot, detection | no | yes (desktop GPU) |
| F11 | Pick pipeline on hardware (test phases 6.5–8) | manipulation, perception, ros_main | **yes** | yes (tty) |
| F12 | Mission: restore `jetank_mission`, navigate → pick → deposit (B6) | mission, web_control | **yes** | yes |
| F13 | IMU mount rotation in the URDF (B7), user-reviewed | description | no | yes (tilt test, review) |
| F14 | Sim regression on the workstation, merge and push, vault update | all changed repos | — | yes (workstation, review) |

Dependencies: F-1 comes before everything else (its code is the first commit in the files it touches and its verify precedes any other run that drives the tracks). F1, F2, F6 and the code parts of F3 and F5 need no hardware and can start right after the F-1 commits. F0.0–F0.6 can start now (F0.2 before any power cycle); F0.7–F0.10 need the probe tool from F1.5. F4 → F5.6 verified → F7 → F8. F9 → F10 → F11 → F12. F13 follows the checker change for row 9.4 and must precede F7b. F0 gates the verify steps of F3, F5 (arm), F11 and F12; F7 and F8 do not need it (they run on `hardware:=mock`). F14 is last, except the early sim run F14.0, which follows wave 5.

---

### F-1 — Hotfix: two live safety bugs in the base driver (before anything else)

Two defects are live today on every run that drives the tracks. Both are small, testable with the tracks off the ground, and are fixed and verified before any other phase touches the robot.

| Item | Files | Change |
|------|-------|--------|
| F-1.1 | `jetank_motor_control/src/motor/robot_controller.cpp`, `src/motor/motor.cpp`, `include/motor.hpp` | **Ctrl-C does not stop the tracks.** The `on_shutdown` lambda captures the node `shared_ptr` (`robot_controller.cpp:260-263`), so the destructor (`:101-105`, the only place `stop()` runs on exit) never runs — its "shutting down" line is absent from all ten saved check logs. Fix: `main()` calls a new `stopOutputs()` after `spin()` returns; the lambda captures only the logger. `Motor::stop()` (`motor.cpp:99`) also forces the PWM channel fully off (`setPWM(pwm, 0, 4096)`, the full-off bit) |
| F-1.2 | `jetank_ros_main/launch/motor_controller.launch.py`, new `jetank_ros_main/tools/pca9685-alloff.service` | **Outputs off when the node dies.** An `OnProcessExit` handler that writes PCA9685 all-channels-off, and `respawn_delay` about 0.2 s (2.0 today, `:28-29`). The service file is a systemd oneshot that does the same write at boot; installing it is a user step with sudo. All-off write: `i2cset -y 7 0x60 0xfd 0x10` (ALL_LED_OFF_H full-off bit — from memory, check the NXP PCA9685 data sheet before use) |
| F-1.3 | `jetank_motor_control/src/motor/robot_controller.cpp`, new `include/jetank_motor_control/cmd_sanitize.hpp`, new `test/test_cmd_sanitize.cpp`, `CMakeLists.txt`; `jetank_manipulation/jetank_manipulation/base_approach_node.py`, `test/test_base_control.py` | **A NaN command is full speed.** `std::min` / `std::max` pass NaN through (`robot_controller.cpp:115-116`); `base_approach_node.py` `_clamp` passes NaN too (`:61-66`, `approach_control` `:113-132`). Fix: a non-finite `linear.x` or `angular.z` → duty 0 on both tracks, treated as a stop, throttled warning, and it does **not** refresh the watchdog. `base_approach_node` publishes zero and aborts on a non-finite target. The driver part is a pure function in `cmd_sanitize.hpp` with a gtest (NaN and ±inf in each field); the approach node gets a pytest. This becomes contract point (0) of F2.2 |

- **Verify (user at tty, tracks off the ground, base alone on domain 87):** Ctrl-C 0.5 s into a 40 % burst → tracks stop at once and `pixi run check --no-ros` row 5.0 PASS; `kill -9` of the node → the launch handler turns all outputs off (row 5.0 PASS); publish a NaN Twist from a terminal → tracks do not move and a warning appears; gtest and pytest pass.
- **Rollback:** `git revert` the F-1 commits (one per repository).
- **Sim impact:** none for the driver (hardware-only); the approach-node guard only rejects non-finite targets.
- **User:** tty. **F0:** not needed.

---

### F0 — Servo-bus power (hardware blocker, user does the physical work)

**Evidence.** 2026-11-25 15:31: all five servos 6.5–6.6 V, servo 4 at tick 437 at rest. In that run the gripper closed to 0.003 m (against its closed stop) and the following open never returned. The 15:56 `--no-ros` run already found 0/5 ping replies, and so did 19:30, while `/dev/ttyTHS1` opens fine, the pack reads 12.58 V, and the idle shunt reading fell from 2.4–3.9 mV to 0.26 mV — almost nothing is drawn from the pack, so the fault is on the supply side, not the data line. Earlier pattern (09-12, 10-11): rail about 4.3 V with only servo 2 answering, which looks like a sagging or current-limited rail. Reuse the vault page `05-Wiki/synthesis/jetank/jetank-hardware-peripherals.md` (bus map, power tree: servo rail = on-board SY8286 buck ≤ 5 A from the 3S pack behind an S-8254AA protection IC, raw Feetech ping method, read-only probe script §8); it lists the root cause as an open question.

**What is excluded and what is left.** The S-8254AA battery protection is **excluded**: the Jetson stayed up through every dropout, so the pack output never opened. The SY8286 does hiccup / auto-recovering thermal shutdown rather than latching (from memory), so a rail that stays dead is not explained by a latched buck. Suspect instead a series element (polyfuse, load switch), an open connection, or a hard short. Sizing: one stalled SCS15 draws about 1.5 A (from memory) against a 5 A rail → a collapse with a **single** servo stalled means a supply fault → D1; a collapse only with `--hold-others` means load budget → F3.3 + D16.

**Leading suspect (to be tested, not assumed):** a stalled gripper servo — no stall relief exists in the driver (B12) — loads the servo rail until something in series opens. F0.8 reproduces exactly that under measurement; F3 removes the load.

**Bench safety.** Attach clip leads or a pigtail with the power off. Put a soft support under the gripper for every torque test. Change connectors only with the servo cable unplugged at the board. F0.1, F0.8, F0.9 and F0.10 run with the charger unplugged. `servo_probe.py` always activates in the order read present → write goal = present → torque on.

| Step | Action (user) | Expected / decision |
|------|---------------|---------------------|
| F0.0 | History: write into the execution log how the rail came back on 2026-10-11 and on 2026-11-06 (switch toggled? pack unplugged? cable reseated? pack charged?) | A rail that returns after a switch cycle alone points to a series element that resets (polyfuse, load switch); one that needs a reseat points to wiring |
| F0.1 | Read-only baseline, charger unplugged: `pixi run check --no-ros`; measure each cell of the pack once with the meter | Note 0.5 pack V, 5.0 idle shunt mV, 2.5 per-servo result; cell spread < 0.05 V |
| F0.2 | **Measure the dead state, touching nothing** — before any power cycle, because the rail came back by itself twice and this evidence disappears on a power cycle. Log whether the charger is plugged, how the Orin is supplied, and the shunt resistor marking (R100 or R010). Meter on servo VCC–GND at the board connector with the cable plugged, using MIN/MAX, then with the cable unplugged at the board; then the SY8286 input capacitor and its EN pin. Then power off and measure the VCC–GND resistance on the cable side | About 0 V = rail off or shorted. Steady 3.5–5 V = buck not regulating (check input and EN). Jumping = hiccup into an overload. ≥ 6 V = supply fine, look at the data line / servo side. Write all readings in the log |
| F0.3 | **Power cycle, smallest action first:** `sudo poweroff`, wait for the LED, switch off and on only, wait 10 s, `pixi run check --no-ros`. Remove the cells only if the servos are still dead; if the board stays off after re-inserting the cells, plug the charger briefly | Record which action brought the rail back. Servos back at ≥ 6.0 V → go to F0.8. Still silent → F0.4 |
| F0.4 | **Is the DC motor rail alive while the servos are silent?** Tracks off the ground, user at tty, F-1 verified: `ROS_DOMAIN_ID=87 pixi run ros2 launch jetank_ros_main motor_controller.launch.py`, and from a second interactive terminal `ROS_DOMAIN_ID=87 pixi run ros2 topic pub --times 20 -r 10 /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.4}}"`, then a zero Twist (every manual burst ends with one). Optional read-only shunt loop in a third terminal: `i2cget -y 7 0x41 0x01 w` (read-only, exempt from the robot mutex) | Criterion: the tracks visibly turn → pack, switch and 12 V path are fine; only the servo buck or its branch is dead (F0.5). Tracks dead too → upstream fault: switch, pack contacts |
| F0.5 | Repeat the F0.2 voltage readings (cable plugged, then unplugged at the board) now that the power cycle is done | ≥ 6.0 V plugged → supply fine, go to F0.6. Low plugged but normal unplugged → a servo or cable loads the rail (F0.6). Low in both → SY8286 branch or board fault → decision D1 (external 6–7.4 V ≥ 5 A regulator for the servo rail) |
| F0.6 | Chain isolation: measure at servo 1's connector (first in the daisy chain), reseat every servo cable, then connect servo 1 alone and add servos 2, 3, 4, 5 one at a time with `check --no-ros` after each | The servo or cable that makes the others drop is the fault |
| F0.7 | Wiggle test: `python3 src/jetank_ros_main/tools/servo_probe.py --watch` (F1.5: pings, per-servo voltage and temperature, pack voltage and shunt, once per second, read-only) while moving each cable and the arm by hand, torque off | No dropouts while wiggling |
| F0.8 | **Controlled gripper-stall reproduction** (rail must be up; charger unplugged; user at tty; multimeter on the servo rail VCC–GND; nothing between the jaws; soft support under the gripper; all five servos connected). `python3 src/jetank_ros_main/tools/servo_probe.py --stall-test 4` runs outside ros2_control with the SCS15 protocol: asks for a typed `yes`, torques servo 4 only. The script does not need the F3.1 calibration: it first closes slowly (1 tick every 20 ms) until the position stops changing for 0.3 s and takes that as the closed stop, then releases, and only then runs the timed stalls against it. First a **sweep**: 2, 3, 5, 10 and 20 ticks beyond the closed stop, 2 s each, logging load and shunt — F3.3's trigger and relief size are set from this sweep. Then it commands the servo 20 ticks beyond the closed stop for 2 s, then 5 s, then 10 s, logging at 10 Hz the servo voltage (reg 62), temperature (reg 63), present load (regs 60–61: sign-magnitude PWM duty in 0.1 % steps, not torque — from memory) and the INA219 shunt. It releases torque after each step, then reads torque enable (reg 40) on all servos and the status ERR byte, and aborts on voltage < 5.5 V, temperature > 60 °C or a lost reply. Repeat once with servos 1–3 also holding torque (`--hold-others`) | Record minimum rail voltage (script and meter), peak shunt, and whether the servos stay on the bus. **Reproduced** means the 11-25 signature: all five servos silent ≥ 10 s after torque release, idle shunt < 1 mV, recovery only by a power cycle. Reproduced with servo 4 alone → supply fault → D1. Reproduced only with `--hold-others` → load budget → F3.3 tracking relief is mandatory before any gripper use, and D16 is decided on these numbers. Not reproduced: three negative repeats before concluding "not the cause"; then keep the rail telemetry of F3.6 running in every later session to catch the next dropout |
| F0.9 | **Measured hold test:** `servo_probe.py --hold 300` (typed `yes`; torques all five at their present positions for 5 minutes, logs each servo's voltage and temperature once per second, torque off at the end) | Minimum voltage ≥ 6.0 V on every servo, no lost reply, temperatures < 55 °C. The script prints min / max per servo and writes `~/jetank_checks/servo-hold-<time>.json`. Run it twice: once in the rest pose and once with the arm placed by hand in its most extended horizontal pose before torque (worst holding load on S2/S3; `--hold 120`), because F0.8 only loads servo 4 |
| F0.10 | **30-minute duty soak:** `servo_probe.py --soak 1800` (typed `yes`): gripper open/close every 30 s plus small arm nudges, telemetry logged once per second. Before F3.6 exists the probe logs it; after F3.6 the same duty can be run under the stack and read from `/diagnostics` | No lost reply, minimum voltage ≥ 6.0 V on every servo, temperatures < 55 °C for the full 30 minutes; `~/jetank_checks/servo-soak-<time>.json` written |

- **Exit gate (for F3 verify, F5 arm verify, F11, F12):** F0.0, F0.2 and F0.3 results written in the log; F0.8 done with numbers recorded; F0.9 passes; F0.10 passes. F0 then closes in one of two ways: **cause removed** (the fault was found and fixed), or **open, mitigated** (cause not found, but F3.3 tracking relief and the F3.6 telemetry are in place). In the second case a rail dropout during an F11 / F12 block voids that block.
- **Before F1.5 exists** only F0.0–F0.6 can be done (F0.7 can use repeated `check --no-ros`).
- **Rollback:** none (no software change). Record what was found in the log.

---

### F1 — Launch and lint blockers (B2, B4, B21) — no hardware

| Item | Package | Files | Change |
|------|---------|-------|--------|
| F1.1 | jetank_web_control | `jetank_web_control/cmd_vel_bridge.py`, `test/test_cmd_vel_bridge.py` | Subscribe teleop only `if teleop_topic:` (same guard as nav/manip, line 109); log "disabled" when empty; add a test for the empty topic |
| F1.2 | jetank_ros_main | `launch/mobile_grasp_hw.launch.py` | Pass `"enable_perception": "false"` to `unified` (the check's B4 regex expects exactly that text). Add `start_detector` (default `true`) so the detector can run as its own process (F6). The lifecycle autostart (`sock_detector_autostart`, poll-based) stays in this launch in both cases, so `/sock_detector` is configured and activated even when it runs as a separate process |
| F1.4 | navigation, description, simulation, perception | each `CMakeLists.txt` | `set(ament_cmake_xmllint_FOUND TRUE)` before `ament_lint_auto_find_test_dependencies()` (pattern already in detection, moveit_config, manipulation). motor_control's line is done in F2 |
| F1.5 | jetank_ros_main | new `tools/servo_probe.py` | Stand-alone SCS15 probe (system python, pyserial + smbus2 like `robot_check.py`; refuses to run while `ros2_control_node` holds `/dev/ttyTHS1`): `--watch` (read-only: ping, voltage reg 62, temperature reg 63 per servo, pack voltage and shunt, 1 Hz), `--dump <id>` (read-only register dump of registers 0–70 for F3.0; 66 moving flag, 69–70 current — from memory), `--hold <s>`, `--stall-test <id>` (sweep and timed stalls) and `--soak <s>` (torque, typed `yes`, bounded, used by F0.8 / F0.9 / F0.10). Every torque mode activates in the order read present → write goal = present → torque on. It is a tool, not the judge: `robot_check.py` is not edited in this phase |
| F1.6 | jetank_web_control | `jetank_web_control/web_control_node.py`, new `test/test_web_security.py` | **The web server is open to any page in the operator's browser.** It binds 0.0.0.0 without authentication today (`web_control_node.py:1825`). Add an aiohttp middleware that rejects POST and WebSocket upgrade requests with a mismatched `Origin`, and require `application/json` on POST. Test: cross-origin POST and upgrade rejected, same-origin accepted, POST with another content type rejected |

F1.3 (web teleop on `/cmd_vel_teleop` behind the bridge) is no longer a separate item: it served no done item on its own and is now part of the teleop-override work in F5.6a, where it is a safety requirement.

- **Verify:** `pixi run build` → 0 failed. `pixi run check --no-ros` (unchanged checker) → B2 PASS, B4 PASS. Behavioural check for B2 / B4: launch `mobile_grasp_hw.launch.py` with `hardware:=mock` for 30 s → no dead processes, and no `stereo_camera_node` from `install/` running. `pixi run -q python -m pytest src/jetank_web_control/test/test_web_security.py` → all pass. `pixi run -q python -m pytest src/jetank_web_control/test/test_cmd_vel_bridge.py` → all pass. `pixi run test && pixi run test-results` → no xmllint failures left. `python3 src/jetank_ros_main/tools/servo_probe.py --watch` prints one line per second (pack voltage even with the servos silent). `pixi run ros2 launch jetank_ros_main mobile_grasp_hw.launch.py --show-args` lists `start_detector`.
- **Rollback:** `git revert` the F1 commit in each touched repository.
- **Sim impact:** `cmd_vel_bridge` defaults are unchanged (sim passes a non-empty teleop topic); the CMake lines only skip a lint; the Origin check accepts the page the server itself serves, so the sim web UI is unaffected.
- **User:** not needed. **F0:** not needed.

---

### F2 — Base driver: clean stop, zero means zero, minimum duty (B10, B11, B14 code)

**Confirmed cause of the 5a.3 FAIL.** `Motor::stop()` writes only the forward and reverse channels; the PWM channel keeps 40 %. The check requires PWM = 0. `robot_check_ros.py pubtest` prints `MARK WATCHDOG` and immediately publishes a zero Twist, which does zero the PWM channel; the check's snapshot usually lands after that zero, so the test normally passes without ever observing the watchdog. When the snapshot lands first, it sees 40 % → FAIL. The H-bridge is off either way (both direction pins low), which is why the current was back to idle.

**Second trap (vault page `jetank-dc-drive-chain.md`):** `Motor::setValue()` computes `255 × (alpha × value + beta)` (`motor.cpp:66-69`), so any non-zero `beta` moves the track at a zero command. `beta` therefore cannot serve as the deadband offset.

| Item | Commit | Files | Change |
|------|--------|-------|--------|
| F2.1a | 1 | `jetank_motor_control/src/motor/motor.cpp`, `include/motor.hpp` | `stop()` already forces the PWM channel fully off since F-1.1. Here: the watchdog path and a zero `setValue()` both end in that same full-off write, so every route to "stopped" leaves PWM 0 |
| F2.1b | 2 (own commit, so it can be reverted alone) | same files | Remove the `fwd_ch`/`rev_ch` (channels 0–3) writes (B10: measured, nothing is wired there) and clear channels 0–3 once at start-up |
| F2.2 | 3 | new `include/jetank_motor_control/duty_map.hpp`, `src/motor/robot_controller.cpp`, `src/motor/motor.cpp`, new `test/test_duty_map.cpp`, `CMakeLists.txt` | Pure forward map in `duty_map.hpp`, used by the node. **Frozen contract**, in this order: (0) Sanitise: non-finite input → both duties 0, no watchdog refresh (F-1.3). (1) Clamp the twist to `max_linear_velocity` / `max_angular_velocity`, compute the wheel speeds, then **proportional desaturation in velocity space** to the wheel speed that corresponds to `max_duty` (today's scaling at `robot_controller.cpp:121-125`, but to v(`max_duty`) instead of `max_linear_velocity`). (2) Mode: *pure spin* when \|v\| < 0.02 m/s and \|w\| > 0, else *drive* (two-mode rule, unproven for arcs until F4.9). (3) Floor: a wheel speed below `min_wheel_speed_straight` / `min_wheel_speed_spin` (the sustained floors measured in F4; default 0) → duty 0 for that track. (4) Forward map per track: sign × (i + (1 − i) × \|v_wheel\| / `max_linear_velocity`), i = the intercept of the mode (`duty_intercept_spin` or `duty_intercept_straight`); a zero command → duty 0 always, whatever alpha and beta are. `max_linear_velocity` is the straight-line speed at **100 % duty** by the kinetic fit (extrapolated; `max_duty` caps what is used). (5) Trim: × `left_motor_alpha` / `right_motor_alpha` per side (as `motor.cpp:68` does today); `beta` is ignored with one warning. (6) Quantisation: byte = int(255 × duty), PWM count = byte × 16 of 4096. **Outside the pure map (and outside the checker): the breakaway kick wrapper.** When a track starts from rest (a sign change counts as a start from rest) the node applies `breakaway_duty_straight` / `breakaway_duty_spin` for `breakaway_ms` (default 0 = off); the kick ends by time, and there is no re-kick within 0.5 s. **Node structure:** a single periodic control tick (50 Hz) owns every PCA9685 write; the callbacks only store the latest command. Watchdog, kick timing and later the e-stop and battery timing use the **steady clock** (`robot_controller.cpp:79,110,201` use the ROS clock today); the watchdog is evaluated in the tick, so the stop comes 1.0 s plus at most one tick after the last command (today 1.0–1.5 s). **Odometry** integrates the **desaturated command twist** (as today, `:137-138`), with zero for a track below its floor and zero during a kick. **Applied-duty report:** the node publishes the applied per-track duty (signed, post-trim, plus mode and kick flag) on `/robot_controller/applied_duty` for the checker. New parameters, all defaulting to today's behaviour: `duty_intercept_straight` 0.0, `duty_intercept_spin` 0.0, `min_wheel_speed_straight` 0.0, `min_wheel_speed_spin` 0.0, `breakaway_duty_straight` 0.0, `breakaway_duty_spin` 0.0, `breakaway_ms` 0, `max_duty` 1.0, `pwm_frequency` (today hard-coded at `motor.cpp:51` as 1600, which is above the PCA9685 range: clamp to 24–1526 Hz and log the actual value; a parameter so F4 can compare frequencies). gtests: points (0)–(6), desaturation, floor, mode switch, quantisation, zero → 0 for any alpha/beta |
| F2.3 | 3 | `jetank_motor_control/CMakeLists.txt` | xmllint offline line (B21); register the gtest |
| F2.4 | later, own commits in jetank_ros_main, **after** F2.1–F2.3 passed the unchanged checker | `jetank_ros_main/tools/robot_check_ros.py`, `tools/robot_check.py` | **No Python mirror of the duty formula.** The check asserts instead: PCA9685 readback == the node's reported applied duty (`/robot_controller/applied_duty`, ± 1 LSB), direction pins match the sign, a zero command → 0, and non-zero duties lie within [intercept, `max_duty`]. Row 5a.3: poll at 10–20 Hz from `MARK END` and PASS when all outputs first read off between 0.9 and 1.3 s (no race with the zero Twist); average several shunt samples. Row 5a.5: replace the hard-coded `> 0.3 m` / `> 1.0 rad` thresholds (`:783-790`) with half of commanded speed × duration computed from the parameters in `motor_params.yaml`. Spin-strength row (`:802-804`): judged on the reported applied duty, not on the velocity fraction. Row 4.2 records the action duration and FAILs above 5 s. New motion case "zero command": a zero Twist for 1 s → PWM 0 and direction off on both sides. New motion case `estop` (own commit, after F5.6b): latency ≤ 0.3 s, outputs stay off 2 s, and stay off after release until `/cmd_vel` has been neutral. The D21 thresholds are tested through a parameter override, not by draining the pack. Attach path for base-only runs: `motor_controller` on domain 87 + `ROS_DOMAIN_ID=87 pixi run check --motion`. `--tests`: after F1.4 the xmllint exemption is removed. Checker row ids are aligned with the plan's step ids. After F4, own commit: "current drawn" becomes FAIL below threshold for duties above breakaway. **Negative control per changed row:** the new 5a.3 run on the pre-F-1 / F2.1a build must FAIL 4 of 4 before it is trusted. Every recorded run logs the checker's git blob hash and the HEAD of every repository |

Interface contract between the two repositories (frozen here): the `/robot_controller/applied_duty` message (per-track signed duty, mode, kick flag) and the parameter names in `motor_params.yaml`. The checker does not re-implement points (0)–(6).

Order that keeps the judge independent: build F2.1–F2.3 with the defaults (same duties as today), run the **old** checker and record the result with hashes (5a.2 must pass; 5a.3 passes whenever the snapshot is not racing, and row 5.0 must pass after the stack stops because of F-1.1 — `stopOutputs()` runs in `main()` after `spin()` returns). Only then apply F2.4 and run again.

- **Verify (no motion):** `pixi run build-motor` → finished; `pixi run test` → `test_duty_map` and `test_cmd_sanitize` pass. `pixi run check` → 5.0 "DC motor outputs idle" PASS after the stack stops (F-1.1).
- **Verify (user at tty, tracks off the ground):** after F2.4, the negative control first (pre-F-1 / F2.1a build: 5a.3 FAIL 4 of 4), then `pixi run check --motion` three times on the new build → 5a.3 PASS for all four directions in all three runs (12 of 12), the zero-command case PASS, 5a.2 driver outputs PASS, readback equals the reported applied duty.
- **Rollback:** `git revert` per commit in jetank_motor_control (F2.1b alone if channels 0–3 turn out to matter); revert F2.4 together with F2.2 (the applied-duty topic and the checker must match).
- **Sim impact:** none — `robot_controller` and `motor.cpp` run only on hardware (`unified` gates them off under `use_sim_time`).
- **User:** tty for the motion runs. **F0:** not needed (decline the arm prompts if the servos are down; the track test still runs).

---

### F3 — Servo driver and gripper (B12, B13) — verify needs F0

**What the evidence says about the 4.2 timeout.** Servo 4 read tick 437 at rest at 15:31, so the open stop was reachable that day; that makes H1 and H2 weak and H3 the lead.

- **H3 (lead):** the bus died mid-move, right after the jaw had been closed to 0.003 m against its stop; the 15:56 run already found the bus dead. The driver holds the last non-zero velocity on a read miss, so the controller saw neither goal nor stall.
- H2 (weak): the jaw reached the stop but 1-tick jitter kept the stall timer from firing (threshold 0.0001 m/s versus 0.0085 m/s per tick at 50 Hz).
- H1 (weak): the open end stop moved after the rebuild.

**Register facts.** Verified: torque enable 40, goal position 42–43, present position 56–57 (`feetech_bus.hpp:69-71`, the only registers the driver defines); the 8-byte block from 56 = position, speed, load, voltage (62), temperature (63), read by `robot_check.py` on hardware with plausible values (6.5 V, 16 °C). From memory, to be confirmed by F3.0 before any write: goal time 44–45, goal speed 46–47, lock 48 (EEPROM lock, **not** a RAM torque limit), max torque 16–17 (EEPROM), P gain 21, clockwise / counter-clockwise dead zone 26–27. The SCS15 has no RAM torque-limit register that this plan relies on.

| Item | Files | Change |
|------|-------|--------|
| F3.0 | — (read-only, F0 passed) | `servo_probe.py --dump 4` (and one arm servo): read registers 0–70, record 5–8 (status return level etc., from memory), 16–17, 40–48, 56–63, 66 and 69–70 in the log, also 21 and 26–27 (P gain, dead zone); compare with the Feetech SCSCL memory table. Marks the from-memory addresses verified or wrong. **Three-step experiment on servo 5 with torque off:** (a) move it by hand — does the goal register follow the present position; (b) write a goal equal to the present position — does that enable torque; (c) record both answers, because the brown-out guard and the activation order of F3.2 depend on them. **3b.3 under-travel:** S2 moved −0.056 rad for −0.1 commanded on 11-25; check that against the dead zone and the P gain read here |
| F3.1 | — (measurement, user at tty) | Torque off: move the jaw by hand to both stops and read servo 4's tick (`servo_probe.py --watch`). Record closed-stop tick, open-stop tick, and the **empty-close tick** (jaws closed on nothing by command, after F3.4). Read `~/jetank_checks/logs-20261125-153129/unified.log` around the gripper goal to confirm or reject H3. **Arm scale check:** the driver uses 195.6 ticks/rad (300° over 1024) while Waveshare's `TTLServo.py` uses about 270.6 (850 ticks per 180°, from memory). Hand-move S2 through a measured 90° and count the ticks; if the scale is wrong, fix `ticks_per_rad` per joint in `ros2_control.xacro` and re-derive the SRDF poses before F11 |
| F3.2 | `jetank_motor_control/src/hardware/jetank_serial_hardware.cpp`, `include/jetank_motor_control/jetank_serial_hardware.hpp`, `src/hardware/feetech_bus.cpp`, `include/jetank_motor_control/feetech_bus.hpp`, new `include/jetank_motor_control/servo_health.hpp`, new `test/test_servo_health.cpp`, new `src/hardware/servo_bus_supervisor.cpp`, `CMakeLists.txt` | **Loss detection by steady clock, with a latched fault and a supervisor.** A silent bus stretches the cycle: reply timeout 12 ms (`kReplyTimeoutMs`) × 5 reads + 5 writes with `expect_write_replies=true` ≈ 120 ms per cycle, so "50 cycles" would be about 6 s. Detection runs only while the component is ACTIVE with the port open. Per servo keep the steady-clock time of the last good **read** and a miss streak; only read misses count (a write counts only on a local TX failure). On a miss: position held, and that servo's write is skipped in the same cycle (halves the stretch). Velocity = Δposition over the steady-clock time since the last good read, and 0 when \|Δtick\| ≤ 1. Throttled warning (once per 2 s) naming the servo once it is silent > 0.3 s. `read()` returns `ERROR` when **any** servo has been silent > 1.0 s (decided D2; "any servo" explicitly includes servo 5 although it is in no controller) — partial silence such as "only servo 2 answers at 4.3 V" trips as well. **After any miss** the driver checks torque enable (reg 40) before it writes a goal to that servo again (or reads the block 40..57 every cycle); goal writes stay suppressed until then (a goal write may re-enable torque on a Feetech servo — from memory, tested in F3.0). A servo that lost torque (it reset) → `ERROR`; the driver never re-enables torque by itself, so a recovering rail cannot snap the arm. The status ERR byte of every reply is kept and published on `/diagnostics` (F3.6). **`on_activate` order:** read present → write goal = present → torque on; a failed initial read is an activation failure (today `jetank_serial_hardware.cpp:188-196` skips it silently and still enables torque). **What controller_manager does (B-11 correction).** On controller_manager 2.54.0 a `read()` ERROR does **not** deactivate the controllers (`controller_manager.cpp:2173-2176`, upstream): the component goes UNCONFIGURED, the controllers stay ACTIVE on frozen handles, `/joint_states` keeps publishing frozen values, and a gripper goal can end SUCCESS with `stalled` → a false "held". So the plugin reports the fault itself: it publishes a latched `/servo_bus/fault` (`std_msgs/Bool`, reliable + transient local) from its own small node (created in `on_init` with `NodeOptions().use_global_arguments(false).start_parameter_services(false)`, absolute topic names). It publishes true only when `on_error` is entered from ACTIVE (`on_activate` failures also call `on_error`), and false after a successful `on_activate`. `on_error` attempts torque-off on every servo, closes the port, logs the per-servo last-seen ages and returns SUCCESS. **`servo_bus_supervisor`** (new non-real-time node, started by the hardware launches when `hardware:=serial`): on fault → `/e_stop_request` `servo:1` (F5.6b) and, after about 0.5 s so `grasp_server` can cancel while the controller is still active, `switch_controller` deactivating gripper, arm and joint_state_broadcaster (BEST_EFFORT); when the fault topic reads false after a relaunch it sends `servo:0`. `grasp_server` and the coordinator treat the fault as an abort (F5.6c). **Recovery = fix the power, confirm 5/5 with `servo_probe.py --watch`, then Ctrl-C and relaunch. Never `set_hardware_component_state … active`** — the controllers would drive to the pre-fault pose. The miss tracking, timeouts and torque guard are a pure state machine in `servo_health.hpp` with `test/test_servo_health.cpp` (gtest, like `duty_map`): single miss, streak, steady-clock timeout with stretched cycles, partial silence, servo 5 alone silent, recovery with torque lost, write suppression, write reply missing does not count |
| F3.3 | the two driver source files of F3.2, new `include/jetank_motor_control/stall_relief.hpp`, new `test/test_stall_relief.cpp`, `CMakeLists.txt`, `config/ros2_control.xacro` | **Tracking stall relief (replaces the torque-limit idea).** New per-joint xacro parameter `stall_relief_ticks` (arm joints: off). Trigger (goal error and no-motion time) and relief size come from the F0.8 sweep and the dead zone read in F3.0 (registers 26–27): a relief smaller than the servo's dead zone would give zero holding torque; start value max(2, dead zone + 1). While the stall condition holds, **every cycle** the driver writes goal = present ∓ `stall_relief_ticks` (toward the commanded side), so the jaw keeps a light force and follows a lost sock down to the empty-close position. Nothing is latched: when the condition no longer holds the commanded goal is written again. The stall-relief timer and the arm stall-watch timer (F3.6) advance only on fresh samples and reset on a miss. The reported state stays the measured position. Optionally also a goal speed for all servos at activate (register 46–47, **only if F3.0 verifies it**), value from D16, so no commanded jump runs at full speed. Pure state machine in `stall_relief.hpp`, pinned in `test/test_stall_relief.cpp`: relief follows a moving present tick, releases when the condition ends, no timer progress on a miss |
| F3.4 | `config/ros2_control.xacro` (gripper_left_joint) | From F3.1: `offset` = closed-stop tick + 3; `ticks_per_rad` = (open-stop tick − 8 − offset) / 0.04. So 0.0 m and 0.04 m both sit just inside the stops and no consumer value changes (`grasp_poses.yaml` 0.04, mission 0.04, the check 0.04) |
| F3.5 | `config/controllers/gripper_controller.yaml` **only** | `stall_velocity_threshold` = 1.5 × 50 / ticks-per-metre from F3.4 (1.5 ticks per 50 Hz cycle; about 0.013 with today's 5875), computed after F3.4 instead of a fixed value, `stall_timeout` 1.0, `goal_tolerance` 0.002 (12 ticks; needed by the held check in F11.1). This file is the hardware path (`moveit_bringup.launch.py` passes it with `--param-file`). The `gripper_controller:` section of `config/jetank_controllers.yaml` is what Gazebo loads and is **left unchanged**; replace the "keep in sync" comment in the hardware file with "intentionally differs from the sim section" |
| F3.6 | same two source files, `package.xml`, `CMakeLists.txt` (`diagnostic_msgs`) | **Rail telemetry.** Round-robin: one 4-byte read of registers 60–63 (load, voltage, temperature) per servo, five servos per second in turn (each servo once per second, ≤ 60 ms of bus time per second). Published as `diagnostic_msgs/DiagnosticArray` on `/diagnostics` (name `jetank_servo_bus`, per-servo load, voltage, temperature, miss streak, last-seen age) from a small node owned by the hardware plugin; WARN level below 6.0 V or above 60 °C. This is what makes the hold tests measurable while ros2_control owns the port, and it covers D12 for the servo rail. **Arm stall watch:** stall relief stays off for S1–S3 (relief under gravity would let the arm creep), so for those joints the driver only flags `stalled` in `/diagnostics` (WARN) when the goal error exceeds 15 ticks with no motion for 2 s — for example the reach pose pressing the gripper into the floor (`grasp_server.py:371-372`). The flag is warn only (decided D22). The `/diagnostics` entry also carries each servo's last status ERR byte and the `/servo_bus/fault` state |
| F3.7 | — (experiment on mock, no hardware; result recorded in the log) | On `hardware:=mock`, drop `name='controller_manager'` in `jetank_moveit_config/launch/moveit_bringup.launch.py:100` in a scratch copy of the launch and start it. If `/gripper_controller/gripper_cmd` comes back, that node name (not a version skew) is the cause of the collapsed action names (comment at `grasp_server.py:66-72`), and F5.1 / F12.2 can lose the `/controller_manager/gripper_cmd` override. Changing the launch file itself is a follow-up decision (residual list), not part of this plan |

**Not planned: EEPROM max torque (16–17, from memory).** It would mean unlock (48), write, re-lock on servo 4, and it persists across power cycles. Only as an explicit decision (D16) if F0.8 shows the rail collapsing even with stall relief; rollback = write back the value recorded in F3.0.

- **Verify (code, no hardware):** `pixi run build-motor`; `pixi run test` → `test_servo_health` and `test_stall_relief` pass; the F3.7 experiment is run and its result logged; `pixi run check` → 3a.2 "3 active", 3a.4 mock grasp SUCCEEDED in about 13 s with 0 gripper waits. Test 1.3 still holds: `xacro … use_sim:=false hardware:=mock` → `mock_components/GenericSystem`, bare → mock (the mock argument must not be silently ignored).
- **Verify (user at tty, F0 passed):** `pixi run check --motion` → 4.2 "gripper to 0.00 m" and "gripper to 0.04 m" both PASS, each returning in under 5 s. Close on a rolled sock (test 4.2): the action returns within about 2 s with `stalled: true`; `ros2 topic echo /diagnostics` shows servo 4 ≥ 6.0 V and < 60 °C after 60 s holding; a meter on the rail agrees. **Pull test:** with the sock held and relief active, lift the arm and pull the sock gently by hand — it must resist; if it slides out, raise `stall_relief_ticks` by one and repeat. `/diagnostics` shows the load of every servo. `ros2 topic hz /joint_states` ≈ 50 Hz before and after F3 (bus time budget). **Loss test on serial, arm in the rest pose or supported:** unplug the servo bus connector at the board (there is no separate servo switch in the power tree; do not use the main switch, it would cut the Jetson) → within about 1.5 s: `ros2 control list_hardware_components` shows unconfigured, interfaces unavailable, `/servo_bus/fault` true, the e-stop latched with source `servo`, the controllers inactive through the supervisor, and a running Grab aborted. Web Release does not clear the stop while the fault persists. After replug + relaunch the arm does not jump.
- **Rollback:** `git revert` per item in jetank_motor_control. `stall_relief_ticks` 0 disables the relief. The old calibration (offset 202, 5875 ticks/m, stall 0.0001 / 10 s, tolerance 0.005) is in git history and in the 2026-06-28 log below.
- **Sim impact:** `ros2_control.xacro` is shared, but the new parameters are read only by `JetankSerialHardware`; `jetank_controllers.yaml` is untouched.
- **Afterwards (F14):** the vault page `jetank-arm-servo-chain.md` (2026-11-04) says `JetankSerialHardware` has no source; that is stale and gets corrected with the F3 behaviour.
- **User:** yes (measurement, tty). **F0:** required for F3.0, F3.1 and the hardware verify; F3.7 needs neither.

---

### F4 — Base calibration on the floor (B9, B14) — user-run

Needs F-1 verified, F2 and the battery gate. Tracks on the floor, 2 m of clear space, tape marks, tape measure, phone video. Straight motion and pure spin are measured and fitted **separately**, and for each the **breakaway** duty (start from rest) and the **kinetic** line (speed versus duty once moving) are different numbers.

**How the node is started.** Every F4 node is started on the private domain inside tmux in this form (not through the launch file), so the duty is capped from the first run: `ROS_DOMAIN_ID=87 pixi run ros2 run jetank_motor_control robot_controller --ros-args --params-file src/jetank_motor_control/config/motor_params.yaml -p max_duty:=0.7`. Spin steps need more than the node allows today (`robot_controller.cpp:116` clamps `angular.z` to `max_angular_velocity` 2.0 = 11 % duty): add `-p max_angular_velocity:=20.0` for F4.2, F4.6 and F4.7 (with the default scale duty = z × 0.055, so z = 9 is about 50 %). PWM frequency runs add `-p pwm_frequency:=<Hz>`.

**How it is commanded.** A self-ending **staircase publisher**, `jetank_ros_main/tools/base_staircase.py` (servo-tools unit): one process, N steps of 2 s each, prints a timestamp per step, asks for a typed `yes`, and always ends with a zero Twist. It is used for F4.3, F4.4, F4.6 and F4.7. Reason: `robot_controller` holds the last duty until the watchdog, so a "3 s" `--times 30` burst actually drives about 4 s (speed overstated by about 30 %), and separate bursts cannot step down while moving (each starts from rest). Where a single manual burst is still used (breakaway steps), it ends with a zero Twist, and the first run at each new duty uses `--times 10`.

**How it is measured.** Speeds come from phone video between tape marks in steady state, not from burst length. Log the pack voltage with every F4 number and calibrate near 11.5 V. "Duty" below is always the applied per-track duty the node reports (F2.2).

| Step | Measure | Result |
|------|---------|--------|
| F4.1 | Straight breakaway: from rest raise the command in steps of 5 % duty until both tracks move the robot. Repeat at `pwm_frequency` 1526, 254 and 100 Hz (50 if needed) — D19: lower PWM frequency first | `breakaway_duty_straight`; keep the PWM frequency with the lower breakaway (and less whine) for all later steps |
| F4.2 | Spin breakaway: from rest raise `angular.z` so duty rises 5 % per step until it turns in place, on the floor type it will work on; same PWM frequencies | `breakaway_duty_spin` (expect clearly more than straight) |
| F4.3 | Straight kinetic line: staircase up over at least three duties above breakaway (for example 40, 55, 70 %), speed from video in the steady part of each step | line fit → `duty_intercept_straight` (where the line crosses zero speed) and `max_linear_velocity` (speed at 100 % duty) |
| F4.4 | Slowest sustained straight speed: staircase down 5 % per step from a moving start until the robot stops | **v_min** = the last speed at which it kept moving (measured, not computed from the intercept); it also becomes `min_wheel_speed_straight` |
| F4.5 | Straightness: over 1.5 m note the sideways drift | `left_motor_alpha` / `right_motor_alpha` trim if the drift is over 10 cm |
| F4.6 | Spin kinetic line: staircase up over at least three duties above spin breakaway, real rate from video. **Spin fit:** w_real = k_s × (d − i_spin), d = applied per-track duty | `duty_intercept_spin` = i_spin; w100 = k_s × (1 − i_spin); `track_width` = 2 × `max_linear_velocity` (from F4.3) / w100; `max_angular_velocity` = k_s × (`max_duty` − i_spin). Paper self-check: 1 rad/s through the forward map must give duty = i_spin + 1/k_s |
| F4.7 | Slowest sustained spin: staircase down from a spinning start until it stops | **w_min** = the last rate at which it kept turning; its wheel speed becomes `min_wheel_speed_spin` |
| F4.8 | Write the values to `motor_params.yaml`: both intercepts, both floors, both breakaway duties, `breakaway_ms` 150, `pwm_frequency`, `max_duty` 0.7 (D4), `max_linear_velocity`, `track_width` and `max_angular_velocity` from the spin fit (no longer 2.0) | commands are now real m/s and rad/s |
| F4.9 | Test phases 5b.1 and 5b.2, n = 3 per direction (0.5 m forward and back, 90° left and right — the 90° turn confirms the spin fit). Two arcs: 0.15 m/s with 0.5 rad/s, and 0.05 m/s with 0.8 rad/s | Odom within 20 % for 0.5 m and for 90° in every run; both arcs are driven smoothly, else record that the two-mode rule fails for arcs (residual item) |
| F4.10 | Stop overshoot: distance travelled after a zero command from v_min and from the F7 mapping speed; angle travelled after a zero command from w_min | overshoot distance and angle in the log (F7.2, F8 and F11 use them) |
| F4.11 | Pulse quantum: the smallest reliable move from one short burst — distance (straight) and angle (spin) | pulse distance and pulse angle in the log (F7.2 pivots, F8 goal tolerances, F11 approach, F12 SEARCH use them) |

**Go / no-go gate before F7, two-tier.** Straight: v_min ≤ 0.15 m/s → pass. Spin: w_min ≤ 1.0 rad/s → pass; 1.0–1.5 rad/s → pass for F7 / F8 only with the rotation shim (or Regulated Pure Pursuit) from the start, a yaw tolerance ≥ 0.4 rad and pulse-and-pause turns; > 1.5 rad/s → stop. On a stop, D19 (decided: lower PWM frequency first) gives the order: the lower PWM frequency if it was not already better; a longer or stronger breakaway kick with a lower sustained duty; pulsed drive for slow speeds (new work in `duty_map.hpp`); or accepting the coarse base and raising the Nav2 and approach limits (F8, F11.2).

- **Files:** `src/jetank_motor_control/config/motor_params.yaml` only (the staircase tool is F1-wave work in the servo-tools unit).
- **Verify:** `pixi run check --motion` (tracks off the ground, checker with F2.4) → every 5a row PASS including 5a.5 and spin-strength with the new scale, zero-command case PASS; 5b.1 / 5b.2 pass on the floor; v_min, w_min, k_s, both breakaway duties, the chosen PWM frequency, the stop overshoot, the pulse quantum and the pack voltage of each number are written in the log (F7, F8 and F11 need them); the go / no-go gate is answered.
- **Rollback:** `git checkout -- config/motor_params.yaml` (or revert the commit); all new parameters back to their defaults and `max_linear_velocity: 1.0`, `max_angular_velocity: 2.0` restore today's behaviour.
- **Note:** sim uses track width 0.14 m (`jetank_controllers.yaml`); the hardware value is measured here and the two are deliberately not unified (deferred item cross-07 in `efficiency-remaining-work-plan.md`).
- **Sim impact:** none (hardware-only YAML).
- **User:** yes. **F0:** not needed.

---

### F5 — Real-robot bring-up launch, teleop override and Stop, e-stop latch at the motor driver, battery policy, web arm path (B17, B18 part)

Today no single launch gives "web UI + base + arm on real servos + grasp server"; the web Grab button answers 503 without `grasp_server`. And today nothing lets the person override the robot: `cmd_vel_bridge` ranks manip above teleop, and on hardware web teleop and Nav2 both publish straight to `/cmd_vel` with no mux (test 12.5).

**`unified.launch.py` is not edited at all** (smaller sim regression surface). Everything the hardware web path needs lives in one new `hw_teleop.launch.py`; the hardware launches call `unified` with `enable_web_control:=false` and include `hw_teleop` instead.

| Item | Package | Files | Change |
|------|---------|-------|--------|
| F5.1 | jetank_ros_main | new `launch/robot_hw.launch.py` | `unified` with `hardware:=serial`, `enable_moveit:=true`, `enable_perception:=false`, `enable_web_control:=false`, `enable_navigation:=false` + `grasp_server` with `grasp_poses.yaml`, `use_sim_time:=false`, `gripper_action:=/controller_manager/gripper_cmd` (may go away after F3.7) + `hw_teleop.launch.py` (F5.6a) + `servo_bus_supervisor` when `hardware:=serial` (F3.2). Arguments: `hardware` (default `serial`; `mock` for dry runs and for F7 / F8), `enable_lidar`, `enable_imu`, `map_name`, `web_max_linear`, `web_max_angular` (the last three are passed on to `hw_teleop`) |
| F5.2 | jetank_web_control | `launch/web_control.launch.py` | New argument `map_name` (default `jetank_map`) → node parameter `sim_map_name` when `sim:=false`, so the real robot saves `~/maps/jetank_map.yaml` instead of `sim_map` |
| F5.3 | — | — | Removed: nothing is forwarded through `unified`; `map_name` and the web limits go through `hw_teleop.launch.py` (F5.6a) |
| F5.4 | jetank_manipulation | `jetank_manipulation/grasp_server.py` | Comment only: make the comment at `:509-515` agree with the value (`/gripper_controller/gripper_cmd` stays the default for sim; hardware launches override). **`grasp.launch.py` and `grasp_poses.yaml` keep `use_sim_time: true`** — flipping the default cannot be tested on the Jetson and would risk the sim; B8 is closed by rule instead: on hardware always start `grasp_server` through `robot_hw` / `mobile_grasp_hw`, which override it |
| F5.5 | workspace | `pixi.toml` (backup first) | Tasks `robot` = `ros2 launch jetank_ros_main robot_hw.launch.py`, `robot-mock` = same with `hardware:=mock`, `pick` = `ros2 launch jetank_ros_main mobile_grasp_hw.launch.py start_detector:=false` (it always includes `hw_teleop`, so web teleop on `/cmd_vel_teleop` and the Stop button are present during every pick). The existing tasks `slam` and `nav2` are bench / sim-only — they start no bridge and no Stop; say so in their task descriptions. Roaming uses `pixi run robot` / `robot-mock` + the web UI only |
| F5.6a | jetank_web_control, jetank_navigation, jetank_ros_main | `jetank_web_control/cmd_vel_bridge.py`, `test/test_cmd_vel_bridge.py`, `jetank_web_control/web_control_node.py` (+ `static/index.html`, `static/app.js`), `jetank_web_control/launch/web_control.launch.py`, `jetank_navigation/launch/nav2_bringup.launch.py`, `launch/slam.launch.py`, new `jetank_ros_main/launch/hw_teleop.launch.py`, `launch/robot_hw.launch.py`, `launch/mobile_grasp_hw.launch.py` | **One owner of `/cmd_vel` on hardware, with the person on top.** **Bridge** — it needs no e-stop logic (the latch is at the sink, F5.6b). Two changes: boolean parameter `teleop_overrides` (default false = today's order, so sim is unchanged; true on hardware), and a **teleop hold-off** `teleop_holdoff_s` (default 0; 2.0 on hardware): nav and manip are suppressed for that long after the last non-zero teleop command — the joystick steers away, the Stop button stops. Unit tests for both. **Hardware wiring:** web teleop → `/cmd_vel_teleop`, approach / mission → `/cmd_vel_manip`, Nav2 → `/cmd_vel_nav` (new `cmd_vel_topic` argument in `nav2_bringup.launch.py` that remaps `cmd_vel` of `controller_server` and `behavior_server`; default `/cmd_vel` keeps sim and the stand-alone `pixi run nav2` as they are), bridge → `/cmd_vel`. **`hw_teleop.launch.py`** is the one place for this: web node + hardware bridge + web limits (`web_max_linear` 0.2, `web_max_angular` set after F4 to at least 1.3 × w_min; the `web_control.launch.py` defaults are 0.5 / 1.0) + `map_name` + the Nav2 wiring (the web node starts Nav2 with `cmd_vel_topic:=/cmd_vel_nav` and the hardware `params_file`, and SLAM with the hardware `slam_params_file`, when `sim:=false` — F7, F8). It is included by `robot_hw.launch.py`, `mobile_grasp_hw.launch.py` and the mission hardware launch (F12.2). **Web node:** Stop (`POST /estop`) publishes `web:1` on `/e_stop_request`, Release publishes `web:0` (and `battery:0` for a soft battery stop, F5.7). It cancels the NavigateToPose goal, the mission and the grasp on the **rising edge of `/e_stop`** (whatever the source), not in the POST handler, and shows the e-stop sources and the battery. **Operator heartbeat** (parameter, on for F7 / F8 / F11 / F12): the web node raises `web:1` if no browser client has been connected for 2–3 s while an autonomous goal is active. This supersedes the 2026-06-26 contract line "Nav2 owns `/cmd_vel` on hardware; `nav_topic` empty" in `sim2real-hardware-mission.md` (decided D15). The arm's stop is the grasp cancel of F5.6c (the trajectory is cancelled and the arm holds position); the power cut stays the last resort |
| F5.6b | jetank_motor_control | `src/motor/robot_controller.cpp` (about 40–60 lines in the node), new `include/jetank_motor_control/estop_latch.hpp`, new `test/test_estop_latch.cpp`, `CMakeLists.txt` (base-estop unit, after the motor-control commits) | **E-stop enforced at the sink, single authority, neutral-before-go.** `robot_controller` owns the latch. `/e_stop_request` is a `std_msgs/String` of the form `"<source>:<0\|1>"`, sources `web`, `servo`, `battery`. One latch bit per source; a release clears only its own bit; the motor stays stopped while any bit is set, whoever publishes `/cmd_vel` — the bridge, a stray terminal, or a simulator that ended up on the same ROS domain. The state is published latched on `/e_stop` (`std_msgs/Bool`, transient local), and the state with its sources on `/diagnostics` (`jetank_estop`). **After the last bit clears the base stays stopped until `/cmd_vel` has been neutral:** an explicit zero Twist or no message for ≥ 0.5 s. So a stream that never stopped (Nav2, a terminal pub, mission SEARCH, a simulator) cannot restart the tracks. The latch is persisted: a flag file under `/run/user/<uid>`; the node starts latched if it exists. Pure logic in `estop_latch.hpp` with `test/test_estop_latch.cpp`: latch, neutral-before-go, per-source bits, battery debounce. Requests come from the web node (`web`), `servo_bus_supervisor` (`servo`, F3.2) and the battery policy inside this node (`battery`, F5.7) |
| F5.6c | jetank_manipulation | `jetank_manipulation/grasp_server.py`, `base_approach_node.py`, `mobile_grasp_coordinator.py`, `test/test_base_control.py`, `test/test_grasp_pose.py` | **The pick can be stopped.** Today `grasp_server` accepts a cancel and never acts on it (`:566-568`, no `is_cancel_requested`), has no busy guard although its callback group is reentrant (`:518`, `:562-564` → two goals interleave arm sequences), and waits for gripper results without a timeout (`:727`). Changes: `grasp_server` checks for cancel between steps and cancels the MoveGroup / gripper goal in flight; rejects a goal while one is running; every gripper / MoveGroup result wait gets a timeout; it aborts on `/e_stop` and on `/servo_bus/fault`. `base_approach_node` aborts on `/e_stop` (publishes one zero and ends ABORTED). The coordinator needs **no** `/e_stop` subscription and no cancel service: it fails through when its sub-actions abort (`mobile_grasp_coordinator.py:239-240, 274-275`); it only treats the servo fault as an abort. Unit tests: cancel mid-sequence, second goal rejected, "result never arrives" hits the timeout, e-stop aborts the approach, servo fault aborts grasp and coordinator. Defaults keep sim behaviour (neither topic is ever true there) |
| F5.7 | jetank_motor_control, jetank_web_control | `src/motor/robot_controller.cpp`, new `include/jetank_motor_control/ina219.hpp`, `package.xml`, `CMakeLists.txt` (`sensor_msgs`, `diagnostic_msgs`); `jetank_web_control/web_control_node.py`, `static/app.js`, `static/index.html` | **Pack voltage while roaming, and the battery policy.** `servo_probe.py` cannot run next to the stack (robot mutex), so `robot_controller` gets an `Ina219` reader class (`ina219.hpp`): its own fd, a single I2C_RDWR / SMBus word read, the median of about 10 reads per second; a value outside 6–13.5 V is "unknown" → WARN, not "low"; it never writes the INA219 configuration. Published as `sensor_msgs/BatteryState` on `/battery_state` plus a `jetank_battery` entry on `/diagnostics`. **Policy (decided D18 + D21), all thresholds parameters:** start gate ≥ 11.4 V at rest. First two untethered sessions: **log only** (parameter `battery_policy:=log`), no automatic stop above 10.0 V. After that: warning at 10.5 V; soft stop at 10.2 V — sets the `battery` bit, raised once per Release (the operator can release it to drive back); hard stop at 9.9 V for 5 s — a `battery` bit that Release does not clear while the pack stays below. The Jetson keeps running; only motion stops. The web status bar shows the voltage and the e-stop sources. This settles D12 |

Web arm control stays the Grab button (`/grasp_object`), decided D5.

- **Verify (unit tests, no hardware):** bridge unit tests cover: default order unchanged; with `teleop_overrides` a non-zero teleop beats a fresh manip and a fresh nav command; during `teleop_holdoff_s` after the last non-zero teleop command nav and manip are suppressed, and they pass again afterwards. `test_estop_latch` passes (latch, neutral-before-go, per-source bits, battery debounce). Manipulation tests of F5.6c pass.
- **Verify (servos mocked, tracks live: off the ground; user at tty):** `pixi run robot-mock` mocks only the servos — the track driver is real, so the tracks are off the ground for this whole block. Three controllers active; `curl -s -o /dev/null -w '%{http_code}' -X POST -H 'Content-Type: application/json' localhost:8080/grab` → 200 and the mock arm runs the preset grasp; `curl localhost:8080/grab/status` ends in success; `POST /estop` during a Grab stops the sequence within one step (through the `/e_stop` rising edge) and a second Grab while one runs is rejected. Wiring check: `ros2 topic info /cmd_vel -v` shows the bridge as the only publisher; the web node publishes `/cmd_vel_teleop`, Nav2 `/cmd_vel_nav`. Publish `/cmd_vel_manip` and `/cmd_vel_nav` test streams from a terminal: joystick input overrides both, and they stay suppressed for 2 s after the stick is released (hold-off test). **Stop path:** press Stop while a terminal keeps publishing `/cmd_vel` 0.3 → PWM 0 within 0.3 s (row 5.0 style read); press Release → still 0 **while the stream continues**; stop the stream for ≥ 0.5 s (or send a zero Twist) → the next command moves the tracks. Restart the node while latched → it starts latched. Close the browser during a test navigation goal with the heartbeat on → the stop latches within 3 s. `ros2 topic echo /battery_state --once` matches row 0.5 within 0.1 V and the web bar shows it; the battery thresholds are exercised through a parameter override (checker `estop` case, F2.4).
- **Verify (floor, F0 and F3 passed) = definition of done 2** (the `estop-web-verify` unit): `pixi run robot` in tmux, open `http://<jetson-ip>:8080`: the joystick drives the base, turns it in place ≥ 90° both ways, and the base stops within one robot length of the release point (13.3); Stop and Release behave on the floor as they did off the ground; Grab moves the real arm through pre-grasp → reach → close → home 3 of 3 times (13.6).
- **Rollback:** delete `robot_hw.launch.py` and `hw_teleop.launch.py`, `git revert` the commits (F5.6a, F5.6b, F5.6c and F5.7 are separate commits in each repository they touch), restore `pixi.toml` from the backup.
- **Sim impact:** `unified.launch.py` is not edited; every new bridge and web parameter defaults to today's behaviour and the bridge tests pin the default order; `robot_controller` is hardware-only. Re-tested on the workstation in F14.
- **User:** for the hardware verify. **F0:** needed for the arm part only.

---

### F6 — Camera start, detector input and detector runtime (B3, B15, B16, B20)

| Item | Package | Files | Change |
|------|---------|-------|--------|
| F6.1 | jetank_ros_main | new `tools/camera_sys.sh` | Starts the camera with the same command `robot_check.py` uses (`source /opt/ros/humble/setup.bash && source install_sys/setup.bash`, `ros2 launch jetank_perception stereo_camera.launch.py namespace:=stereo_camera publish_camera_transforms:=false`, extra arguments passed through). Difference from the check: `robot_check.py`'s `start()` passes the **inherited** environment; the script instead starts from a clean one (`env -i` with `HOME`, `USER`, `PATH=/usr/bin:/bin`, `ROS_DOMAIN_ID` default 42, `RMW_IMPLEMENTATION`, `ROS_LOCALHOST_ONLY`, and `FASTRTPS_DEFAULT_PROFILES_FILE` if one is used — roaming stacks run with `ROS_LOCALHOST_ONLY=1`, see the Rules), because a pixi task hands down pixi's library and Python paths. `--build` runs the `build_sys` / `install_sys` colcon command the same clean way |
| F6.2 | workspace | `pixi.toml` (backup of `pixi.toml` **and** `pixi.lock` first) | Task `camera` = `bash src/jetank_ros_main/tools/camera_sys.sh`; point `stereo-camera` at the same script (the pixi camera cannot work). Task `detector` = `ros2 launch jetank_ros_main detector_hw.launch.py` in the `detect` environment (F6.5). **Environment consistency — compare versions first, change nothing unless needed:** `pixi list` (default) versus `pixi list -e detect` for `ros-humble-rclpy`, the message packages (`-lifecycle-msgs`, `-vision-msgs`, `-sensor-msgs`), `-cv-bridge`, `python`, `numpy`, `opencv`. Same rclpy and message versions and the same Python minor → leave the solve groups as they are. Only if rclpy or the message versions differ: change the solve group (`detect = { features = ["detect"], solve-group = "robot" }`) or pin the packages in the feature, with this gate: save the whole `pixi list` of the default env before and after and `diff` — `python`, `numpy`, `opencv`, `controller-manager` (2.54.0) and the controllers (2.53.1) must be identical; any change in the default env → restore both backups. The `robot` solve group also contains the workstation's `dev` environment (`pixi.toml:169`), so a solve-group edit re-solves the linux-64 lock too: the workstation must `pixi install` and pass the early sim run (F14.0) before the change is kept. Every `pixi install` and every `pixi.toml` / `pixi.lock` edit runs under **both** mutexes (no build and no robot stack meanwhile) |
| F6.3 | jetank_detection | `jetank_detection/sock_detector_node.py`, `jetank_detection/capture_frames.py`, `launch/detect.launch.py`, `test/test_logic.py` | New parameter `input_compressed` (default `false`, so sim is unchanged) in the detector **and in `capture_frames`**: subscribe `<input_image_topic>/compressed` as `CompressedImage` and decode to BGR. Benefits: no 27 MB/s raw stream between processes, and inference sees the same JPEG frames the dataset is captured from. Which left image (raw or rectified) is settled by the F9.0 gate (D6) |
| F6.4 | — | — | Removed from the plan: a camera launch argument for the raw stream is a follow-up (residual list); nothing in this plan forces an `install_sys` rebuild |
| F6.5 | jetank_ros_main | new `launch/detector_hw.launch.py`; `launch/mobile_grasp_hw.launch.py` | One definition of the hardware detector, used by both the `detector` task and `mobile_grasp_hw` (when `start_detector:=true`): the scoped `detections_topic` / `debug_image_topic` from the topic contract, `input_image_topic`, `input_compressed:=true`, `model_path_real` (default `~/models/sock_real.pt`), `confidence` (default 0.5), `continuous:=true`, and `autostart` (default `true`: poll, configure, activate). So a stand-alone detector gets the same topics and confidence as the in-launch one, and it is always clear who activates `/sock_detector`: `detector_hw` when run alone, `mobile_grasp_hw`'s autostart when the stack runs (it is idempotent on an already active node) |
| F6.6 | jetank_ros_main (own commit, after F6.3–F6.5 passed the old checker) | `tools/robot_check.py` | B3 row: PASS when the detector **and** `capture_frames` support compressed input; otherwise WARN as today (`test_cameras` staying raw-only is a residual item and does not hold the row). Row 14.2: additionally requires a sidecar `~/models/sock_real.json` (sha256 of the `.pt`, class names == [sock], the F10.2 metrics). Negative control for each changed row recorded (checker rule) |
| F6.7 | — (measurement, no motion) | — | `pixi run -e detect python -c "import torch; print(torch.__version__, torch.cuda.is_available())"`, then time `yolo11n.pt` on ten captured 640×360 frames **with the camera and `robot-mock` running** (tracks off the ground); the figure is the median of frames 2–10 |

**Decision gate after F6.7 (D7).** GPU available → stay in the pixi `detect` env. GPU not available and CPU inference ≤ 0.4 s per frame (median of frames 2–10, measured under that load) → accept CPU for the on-demand pick (the detector's rate limit is 5 Hz anyway). Slower → run the detector under system ROS like the camera (JetPack torch wheels are Python 3.10 only and the pixi env must not pin Python 3.10; `install_sys` already contains `jetank_detection`); that adds a `detector_sys.sh` next to `camera_sys.sh` and replaces the `detector` task. The TensorRT backend is not implemented (`backends.py` raises NotImplementedError) and is out of scope unless latency forces it.

- **Verify:** the F6.2 version comparison is written in the log (and, only if the solve group or a pin was changed, the `pixi list` diff of the default env is empty), then `pixi run check` in the **default** env → 3a.2 "3 active" and 3a.4 mock grasp SUCCEEDED (proves the controller workaround survived). `pixi run camera` from inside a pixi task → `CSI sensors open`; `check` rows 6.1 and 6.4 PASS while it runs. Detector test with the stock model, passed explicitly: `pixi run detector -- model_path_real:=/tmp/yolo11n.pt` (never a placeholder file at `~/models/sock_real.pt`, which would make row 14.2 lie) → the node reaches `active` by itself, infers from the compressed topic, and `/detections/socks` (the contract name) publishes at 2–5 Hz with stamps within 0.5 s of the image stamp. `pixi run check --no-ros` → B3 PASS after F6.6.
- **Rollback:** restore `pixi.toml` and `pixi.lock` from the backups and run `pixi install` (both mutexes); `git revert` in jetank_detection and jetank_ros_main; `input_compressed:=false` restores the raw path.
- **Sim impact:** detector and `capture_frames` defaults unchanged; jetank_perception is not touched.
- **User:** not needed. **F0:** not needed.

---

### F7 — SLAM mapping and a saved map (test phase 11) — user-run

Needs F4 (the base must turn on the floor; its gate answered), F5.2 (map name), F5.6 verified (Stop, neutral-before-go and teleop override), the hardware parameter files below, the battery gate, and tmux.

**Always `hardware:=mock`, arm strapped.** F7 and F8 run with the servos mocked and the arm strapped in the F7.0 pose, so the servo rail cannot interrupt mapping or navigation and F0 is not needed.

Start: `pixi run robot-mock` in tmux (operator heartbeat on), then in the web UI press Start mapping (it launches `slam.launch.py` with the hardware `slam_params_file`; base and lidar are already up), drive with the joystick, press Save map. Decided on 2026-06-08: mapping is teleop-only and navigation uses the saved map only. `pixi run slam` is bench / sim-only (no bridge, no Stop) and is not used for roaming; never run it next to the web mapping (the web button kills any other `async_slam_toolbox_node`).

**Hardware-only parameter files from the start.** New `jetank_navigation/config/slam/slam_toolbox_hw.yaml` (a copy of `slam_toolbox.yaml` with the values below) and `config/nav2/nav2_params_hw.yaml` (F8), passed as `slam_params_file` / `params_file` when `sim:=false` (web node, and new arguments in `slam.launch.py` / `nav2_bringup.launch.py` whose defaults are today's files). The shared `slam_toolbox.yaml` and `nav2_params.yaml` are untouched. Values in the slam hw file: `min_laser_range` 0.18 (lidar self-hit mask, mirrors the sim `lidar.xacro`), `minimum_time_interval` 0.2, `link_scan_maximum_distance` 1.5, `loop_search_maximum_distance` 3.0, `loop_search_space_dimension` 8.0, `enable_interactive_mode` false.

| Step | Action | Pass |
|------|--------|------|
| F7.0 | **Arm and camera position.** With `hardware:=mock` the arm and the camera tilt are limp and can droop into the lidar's field: fold the arm to its rest pose and strap it (and the camera tilt) before driving, and keep exactly this pose for mapping and navigation. Record the nearest range and the occluded sector of the scan in this pose | Test 10.5 in exactly this configuration: nothing from the arm, camera or cables beyond the 0.18 m mask; nearest range and occluded sector in the log |
| F7.1 | Test 10.4 (box 0.5 m in front) | Scan geometry right, else fix the `laser` joint yaw in `jetank_description/urdf/components/lidar.xacro` |
| F7.2 | Tape a start mark (position and heading) and measure two room dimensions with the tape measure. Drive one room at about 1.2 × v_min in wide arcs; pivot in 20–30° bursts with a 1 s pause, never a continuous spin (F4.11 pulse quantum); return to the start mark. Save halfway under another name as a safety copy | Tests 11.2 / 11.3, and: the taped room dimensions agree with the map within 0.10 m or 5 %; walls ≤ 2–3 cells thick; the pose back at the start mark is within 0.2 m and 10° |
| F7.3 | Save map; copy `~/maps/jetank_map.*` to the desktop | `~/maps/jetank_map.yaml` + `.pgm` exist and are newer than the session start |

- **Contingency F7b — gyro-fused odometry** (only if F7.2 fails twice with the driving style above, or if F8 localisation fails after the F8.2 steps; open-loop odometry is the weak point). Size: about one working day. Needs F13 (IMU frame) first. Design: a new `jetank_navigation/config/ekf.yaml` in which `/odom` contributes vx only and the IMU the yaw rate only, `two_d_mode` true, a realistic gyro variance, and a zero-velocity bias update when the duty has been 0 for > 0.3 s. This adds `ros-humble-robot-localization` to `pixi.toml` (backups first, both mutexes, the `pixi list` diff gate of F6.2), a `publish_odom_tf` parameter in `robot_controller.cpp` (default true; false when the EKF publishes `odom→base_footprint`), and the EKF wiring behind an `enable_ekf` argument in `robot_hw.launch.py`. Option without a new dependency: fuse the gyro yaw inside `robot_controller`. The IMU sits on `S1_link`, so the arm must stay strapped while it is used. Verify: 60 s at rest drifts < 1° yaw; 90° on the floor → fused yaw within 10 %; F7.2 passes. Rollback: `enable_ekf:=false`, revert, restore `pixi.toml`.
- **Files (normal path):** `jetank_navigation/config/slam/slam_toolbox_hw.yaml` (nav-config unit), the `slam_params_file` argument in `slam.launch.py` (nav-launch unit); artefact `~/maps/jetank_map.*`.
- **Rollback:** delete the map files; `git revert` in jetank_navigation.
- **Sim impact:** none — the shared `slam_toolbox.yaml` is untouched and the new launch argument defaults to it.
- **User:** yes. **F0:** not needed (always mock, see F7.0).

---

### F8 — Nav2 + AMCL on the saved map (test phase 12) — user-run

Needs F7, F5.6, the battery gate, tmux, and the arm/camera strapped in the F7.0 pose (always `hardware:=mock`, as in F7).

Start: `pixi run robot-mock` (operator heartbeat on), web UI Start navigation (launches `nav2_bringup.launch.py map:=~/maps/jetank_map.yaml cmd_vel_topic:=/cmd_vel_nav params_file:=<nav2_params_hw.yaml>` and seeds the initial pose from the node parameters, default 0, 0, 0 — start the robot on the F7.2 start mark). `pixi run nav2` is bench / sim-only (no bridge, no Stop) and is not used for roaming.

All F8 values go into the hardware-only `jetank_navigation/config/nav2/nav2_params_hw.yaml` (a copy of `nav2_params.yaml` created with the F4 numbers before F7; the shared file is untouched).

Facts from the code that shape the tuning: no velocity smoother is launched, and none is added — it would ramp commands through the region below the floor; DWB limits are `max_vel_x` 0.3, `max_vel_theta` 1.0, `min_speed_xy` 0.0, `min_speed_theta` 0.0; goal tolerances are 0.25 m and 0.15 rad; the AMCL values staged in `mapping-nav-separation-plan.md` Phase 2 are already in `nav2_params.yaml`.

**Minimum speeds.** After F2/F4 the base cannot sustain less than v_min (straight) and w_min (spin), the measured slowest sustained speeds, and the driver outputs duty 0 for a track below its floor. DWB's `min_speed_xy` / `min_speed_theta` reject a sample only when **both** its linear and angular speed are below the minima (verified upstream, `xy_theta_iterator.cpp:95-111`), so arcs whose inner track is near zero are still sampled. The mitigation is to make rotation and translation separate moves (rotation shim) rather than to trust the two parameters alone. Recoveries have the same problem: below the floor they never move the robot while open-loop odometry reports progress — a fake success.

| Item | Files | Change |
|------|-------|--------|
| F8.0 (always) | `jetank_navigation/config/nav2/nav2_params_hw.yaml` | **Controller:** `min_speed_xy` = v_min × 1.1 and `min_speed_theta` = w_min × 1.1 from the F4 log; `max_vel_x` / `max_vel_theta` no higher than the measured speeds at `max_duty`; `max_speed_xy` = `max_vel_x`; `trans_stopped_velocity` ≥ `max_vel_x`; acceleration × `sim_time` ≥ 1.2 × the minimum speeds; v_min × `sim_time` < `xy_goal_tolerance`; `movement_time_allowance` about 20 s; `yaw_goal_tolerance` at least w_min × 0.3 s (one coarse correction step), not below 0.15, and ≥ 0.4 in the 1.0–1.5 rad/s tier of the F4 gate. **Behavior server:** `backup` minimum speed = v_min × 1.1 (the default BT BackUp uses 0.05 m/s; it has no accel / decel limits), `min_rotational_vel` = w_min × 1.1 (default 0.4), `max_rotational_vel` = DWB `max_vel_theta`, `rotational_acc_lim` ≥ 3.2. **Lidar mask:** AMCL `laser_min_range` 0.18, costmap `obstacle_min_range` 0.18 (same mask as the slam file). **Costmaps:** `robot_radius` = measured with the arm in the F7.0 pose; inflation radius 0.30–0.35 with cost scaling 3–4; obstacle layer instead of voxel layer. **Branch:** if w_min × 1.1 ≥ `max_vel_theta` (1.0 at `nav2_params.yaml:140`) there is no usable angular range: raise `max_vel_theta` to 1.5 × w_min with `acc_lim_theta` to match and apply F8.1 from the start |
| F8.1 | same | Applied from the start when the F8.0 branch fires, in the 1.0–1.5 rad/s tier, or when an F4.9 arc was rough; otherwise if the robot hunts around the goal heading or cannot start a path that needs a turn first: wrap DWB in `nav2_rotation_shim_controller` (part of the installed navigation2 set) so heading alignment is one in-place rotation. Shim parameters: `rotate_to_heading_angular_vel` = w_min × 1.2, `max_angular_accel` ≥ w_min × 1.1 × controller frequency, `rotate_to_goal_heading` true, `angular_dist_threshold` about 0.4, `simulate_ahead_time` 1.0. **Named fallback: Regulated Pure Pursuit** (`desired_linear_vel` about 1.3 × v_min, `min_approach_linear_velocity` and `regulated_linear_scaling_min_speed` = v_min × 1.1, `use_rotate_to_heading` true). No MPPI. No velocity smoother |
| F8.2 | same | Localisation, in this order: first confirm the yaw scale (F4.9) and the lidar mask; jitter → `sigma_hit` 0.12–0.15; trailing after turns → raise `alpha1` only; still unstable → F7b |
| F8.3 | same | Goal accuracy: tighten `xy_goal_tolerance` to 0.15 only after the verify below passes at 0.25, and never below v_min × `sim_time` or the F4.10 overshoot |

- **Verify = definition of done 3:** tests 12.1, 12.2, 12.4 as written: lifecycle "Managed nodes are active"; `/amcl_pose` within 0.3 m of the true pose after 1 m of driving. Goals: taped marks at known map coordinates; three web navigate goals 1–2 m away, each reached within 0.35 m measured by tape, 3 of 3, each in ≤ 90 s with ≤ 2 recoveries (this criterion supersedes the "0.15 m" of test 12.3 above). A box placed on the path after planning is a separate, separately counted run. Hand-triggered `/backup` and `/spin` actions really move the robot (tape, not odometry). During one goal, joystick input overrides Nav2 and Stop halts it; after Release the robot does not resume by itself (F5.6).
- **Rollback:** `git revert` in jetank_navigation (each tuning step its own commit); starting Nav2 without `params_file` restores the shared values.
- **Sim impact:** none — the hardware values live in `nav2_params_hw.yaml`, selected only when `sim:=false`; the shared `nav2_params.yaml` is untouched and the new launch arguments default to today's files.
- **User:** yes. **F0:** not needed.

---

### F9 — Real sock dataset (user-run; reuses `sock-detection-plan.md` §4 and `sock-sim-autotrain-plan.md`)

Decided earlier: YOLO11n, single class `sock`, a separate real model, 400–600 labelled images as the target (the count gate is stated once, in F9.3), capture and label with the web UI, never train in the pixi env. Reuse `jetank_detection/capture_frames.py` (timed bulk capture, compressed input after F6.3) and `scripts/prepare_dataset.py`.

| Step | Action | Pass |
|------|--------|------|
| F9.0 | **Gate before any capture or label: raw versus rectified.** The detector's box is applied to the disparity image, which is computed from rectified images, while the web stream is the unrectified left image. Decide it from the rectification map, not by eye: compute the maximum pixel displacement of `cv2.initUndistortRectifyMap` on the left-camera calibration (over the image area the detector uses). With the camera running, `ros2 topic list` (system ROS) confirms the name of the rectified compressed topic | Maximum displacement ≤ 3 px → keep raw-left compressed. > 3 px → switch **both** the web stream and the detector to the rectified-left compressed topic in `jetank_ros_main/config/topics.yaml` (the contract enforces that they stay paired) before capturing anything. Record the choice as D6 |
| F9.1 | `pixi run camera` + `pixi run robot-mock` in tmux (servos mocked, tracks live); drive around and press Capture in the web UI (test 13.5), or run `capture_frames`. Vary floor, sock colour and shape, lighting, distance 0.2–1.5 m; camera tilt as it will be during the pick (F11) | JPEGs in `~/datasets/detection` |
| F9.2 | Label in the web Annotate tab (auto-boxes miss white socks: draw those by hand); save empty labels for negatives | every kept image has a `.txt` |
| F9.3 | Do **not** run `prepare_dataset.py` on the Jetson for training: it symlinks absolute Jetson paths (`:63`) and writes an absolute `path:` into `data.yaml` (`:112`). Either run it on the desktop after F9.5, or use `--copy` and correct `path:` there. On the Jetson only run it once as a count check (`pixi run python src/jetank_detection/scripts/prepare_dataset.py --src ~/datasets/detection --out ~/datasets/detection/yolo --val-frac 0.2 --names sock`) | **Dataset-count gate (the only place it is stated):** counts printed: ≥ 300 train images, ≥ 15 % negatives. The train / val split is **by capture session** (whole sessions go to one side), not by random frame |
| F9.4 | Held-out test set: ≥ 100 frames (≥ 60 with a sock, ≥ 30 negatives including look-alikes), from **different sessions** than the training captures, **labelled** in the Annotate tab like the rest, kept out of `--src`. The set is frozen; it is replaced after two retrain decisions have been made on it | `~/datasets/detection_test/` with ≥ 100 jpg and as many txt; file list and date in the log |
| F9.5 | **Backup off the Jetson before F10.1:** rsync the raw folders, not the symlinked `yolo` folder: `rsync -a --exclude yolo ~/datasets/detection ~/datasets/detection_test <desktop>:jetank-backup/`; same for `~/maps` and the `pixi.toml.bak-*` / `pixi.lock.bak-*` files | file counts match on both sides |

- **Rollback:** none (data only). **User:** yes. **F0:** not needed.

---

### F10 — Train and deploy `sock_real.pt` (B5)

| Step | Where | Action | Pass |
|------|-------|--------|------|
| F10.1 | Desktop with the RTX 3080 (the sim model was trained there in 2.6 min), venv `~/.venvs/jetank-train` | Dataset already on the desktop from F9.5 (raw images and labels): run `prepare_dataset.py` on the desktop copy, then train: `yolo detect train model=yolo11n.pt data=data.yaml epochs=100 imgsz=640 batch=16 hsv_s=0.5 degrees=15 flipud=0.3` | training finishes |
| F10.2 | Desktop | `yolo val` on the frozen held-out set (`detection_test`, F9.4) | Gate: precision ≥ 0.90 and recall ≥ 0.80 **at confidence 0.5** (the value the detector runs with); mAP@0.5 ≥ 0.80 (targets from `sock-detection-plan.md` §6); below that → more data (F9; each such retrain decision counts toward replacing the held-out set) |
| F10.3 | Jetson | `mkdir -p ~/models`, copy `best.pt` to `~/models/sock_real.pt` and write the sidecar `~/models/sock_real.json` (sha256 of the `.pt`, class names == [sock], the F10.2 metrics) | `pixi run check --no-ros` → 14.2 PASS (model and sidecar, F6.6) |
| F10.4 | Jetson, no motion | `pixi run camera`, `pixi run detector` (it configures and activates itself, F6.5); enable the web Detections overlay. 20 live sock placements on the floor at varied positions and distances; then 2 minutes of a sock-free floor | ≥ 16 of 20 placements detected; 0 boxes during the 2 sock-free minutes; tests 14.4 and 14.5 recorded |

- **Rollback:** remove `~/models/sock_real.pt` and its sidecar (the detector then idles with a warning).
- **User:** yes (desktop). **F0:** not needed. Definition of done 1 needs
  F10.3 together with F-1, F0–F3, F6 and F13 (see the done table).

---

### F11 — Pick pipeline on hardware (test phases 6.5–8) — needs F0, F3, F4, F5.6, F10

Three tmux windows: `pixi run camera`, `pixi run detector`, `pixi run pick` (the F5.5 task: `mobile_grasp_hw.launch.py start_detector:=false`; it includes `hw_teleop`, so web control is always there; its autostart still configures and activates `/sock_detector`, and `detector_hw` passes the same topics and confidence — F6.5). The bridge in this launch runs with teleop override and hold-off (F5.6a), the latch sits in `robot_controller` (F5.6b), `servo_bus_supervisor` runs (F3.2) and the operator heartbeat is on, so the Stop button and joystick are available during the whole pick.

| Item | Package | Files | Change |
|------|---------|-------|--------|
| F11.1 | jetank_manipulation | `jetank_manipulation/grasp_server.py`, `test/test_grasp_pose.py` | **Held check (B18).** With `close_width` 0.0 and the old `goal_tolerance` 0.005 anything thinner than 5 mm reads as "goal reached", so the result flags alone are blind there. Held = all three: a **fresh** `/joint_states` sample (stamp after the gripper result, age < 0.5 s — a frozen bus must not read as "held"), no `/servo_bus/fault`, and `gripper_left_joint` position − `empty_close_width` > `held_min_delta` (new parameters; `empty_close_width` is the empty-close width measured in F3.1; `held_min_delta` default 0.002 m ≈ 12 ticks, matching the 0.002 tolerance set in F3.5). Otherwise the grasp result is failure instead of unconditional success. With tracking relief (F3.3) a lost sock lets the jaw travel to the empty-close position, so a plain read is enough at any later moment; `~/check_held` (Trigger service on `grasp_server`) is that read, used after the park and by the mission before DEPOSIT. A missing gripper server becomes a failure on hardware (`require_gripper`, default false so sim is unchanged). Limit that remains, accepted (decided D17): a single thin sock layer compressed under about 2 mm is not detectable |
| F11.2 | jetank_manipulation | new `config/mobile_grasp_hw.yaml` | Hardware values in one place: `arm_reach`, `approach_standoff`, `max_lin`, `max_ang`, `heading_tol`, `close_width`, `empty_close_width`, `held_min_delta`, `require_gripper: true`. Start from today's defaults; `max_lin` / `max_ang` must be above v_min / w_min, the measured slowest sustained speeds from F4.4 / F4.7 |
| F11.3 | jetank_ros_main | `launch/mobile_grasp_hw.launch.py` | Load F11.2's file |

Run test phases 7.2–7.5 and 8.1–8.3 in order. Tuning levers recorded on 2026-06-10: `close_width` (about half the sock thickness if it slips), `approach_standoff` and `center_tol_frac` for sideways misses, end the approach within 1.5 m of the sock for reliable segmentation, and `stall_relief_ticks` (F3.3) if the sock slips or the servo runs hot.

Known risks to settle here:

- **Camera tilt (servo 5).** Near 0.2 m the sock can leave the camera's view. S5 is torque-held but belongs to no controller. Find one fixed tilt that sees both 1.5 m and the grasp spot (and use it in F9.1); if none exists, a position controller for `S5_joint` is new work to decide then.
- **Reach pose versus floor.** Before the first pick, run the grasp once over a sheet of paper: the paper must still slide under the closed jaws at `grasp_reach`. If the gripper presses on the floor (S2/S3 `stalled` flag in `/diagnostics`), lower the reach by a few degrees in `jetank_moveit_config/config/jetank.srdf` (`grasp_reach`), its own commit.
- **Approach speeds.** The base cannot sustain less than v_min / w_min (the measured slowest sustained speeds, F4.4 / F4.7), so `max_lin` / `max_ang` must be above them; if the proportional approach oscillates around the heading tolerance, widen `heading_tol` or lower `k_ang` in F11.2.
- **Power.** Camera + detector + MoveIt at 15 W: check `tegrastats`; switch to the 25 W mode if the detector or planner starves (test 15.4, D11). Watch the servo rail on `/diagnostics` (F3.6) during every grasp.

**Held-check calibration, before the block.** 10 empty closes and 10 closes per sock type: the two sets of readings must not overlap around `empty_close_width` + `held_min_delta`. Fault injection, each detected 3 of 3: the sock pulled out after the close (`~/check_held` turns false), and the servo bus unplugged (fault → abort, never "held").

**Pre-registered demonstration (D13).** Before the 10 trials write down and freeze in the log: the config hashes (HEAD of every repository, `mobile_grasp_hw.yaml`, model sha256), the grid of 10 sock positions, the named socks, the floor, and the pack voltage. Then ten consecutive trials, none dropped. Success = the Trigger reports success AND the sock is off the floor AND it is still in the jaws 10 s after the park. Report a 2×2 table (reported × physical). A rail dropout voids the block (F0 exit); a Stop counts as a failure. Pass: ≥ 7 of 10 with zero false successes. The result is reported as a demonstration under these frozen conditions, not as a reliability figure.

- **Verify:** 7.4 with a joystick override and a Stop during the approach (base halts, approach aborts cleanly); Stop during GRASP (arm mid-sequence) cancels the arm motion and the coordinator fails through; after Release nothing moves until a new pick is triggered; 8.1 one full pick with the sock lifted and the held check true; the held-check calibration and both fault injections above; 8.2 = the pre-registered block above (≥ 7 of 10, zero false successes, 2×2 table in the log); 8.3 no-sock run aborts cleanly and the base stops.
- **Rollback:** `git revert` per repository; `held_min_delta: 0.0` and `require_gripper: false` disable the held check.
- **Sim impact:** `grasp_server` defaults keep sim behaviour (no `empty_close_width` → check off).
- **User:** yes (tty, within reach of the robot). **F0:** required.

---

### F12 — Mission: navigate → search → pick → deposit (B6) — needs F8 and F11

The drop of definition of done 4 exists only in `jetank_mission` (DEPOSIT = navigate to the second map click, open the gripper; decided 2026-06-08). The package was built on another machine, is listed in `jetank_ros_main/jetank.repos` (`git@github.com:kvgork/jetank_mission.git`) and was never cloned into this workspace. Decided D10: clone it. Reuse what it already contains instead of rebuilding: `launch/web_mission_hw.launch.py`, `fastdds_udp_only.xml`, `test/test_mission_fsm.py` (33 tests), `docs/fetch-sock-mission.md`, and the unapplied fix plan `plans/single-mission-guard-plan.md`.

| Step | Action | Pass |
|------|--------|------|
| F12.1 | `git clone git@github.com:kvgork/jetank_mission.git src/jetank_mission` (user's network and key; do **not** run `vcs import` over the whole `.repos` file — it would touch the other repositories' branches). Branch `fix/real-robot-bringup-2026-11` | package present; `pixi run build` → 11 packages; `test_mission_fsm.py` 33 tests pass before any edit. If the package needs anything not in `pixi.toml`, add it through the workspace-env unit with the `pixi list` gate of F6.2 |
| F12.2 | Audit `launch/web_mission_hw.launch.py` against this plan and fix in that repository: camera off in pixi (B4 class), detector via `detector_hw` (B16), `hardware:=serial` with `servo_bus_supervisor`, `unified` called with `enable_web_control:=false` and `hw_teleop.launch.py` included instead (bridge with teleop override and hold-off, web limits, heartbeat — F5.6a, D15), Nav2 started with `cmd_vel_topic:=/cmd_vel_nav` and the hardware `params_file` (F8), gripper action `/controller_manager/gripper_cmd` (unless F3.7 removed the need), `use_sim_time:=false`, `mobile_grasp_hw.yaml` loaded. The mission is cancelled by the web node on the rising edge of `/e_stop` and must end in a clean CANCELLED. **Navigation items:** the navigation goal is offset 0.6–0.8 m short of the sock; SEARCH is step-and-stare (pulse turn, pause, detect — F4.11), not a continuous spin; the carry pose is checked against test 10.5 (no lidar self-hits beyond the 0.18 m mask); planner tolerance 0.25 | `--show-args` works; dry run with `hardware:=mock` (tracks off the ground) reaches "Managed nodes are active" |
| F12.3 | **Required before any success counts** — the three known defects (vault page `05-Wiki/synthesis/jetank/jetank_mission.md`), following `plans/single-mission-guard-plan.md`, plus a fourth required item: (1) concurrent `RunMission` goals are accepted → reject when busy; (2) Nav2 and gripper terminal status is not inspected, so an aborted navigation reads as success → check it, and use the F11.1 held result; (3) a cancel during SEARCH ends ABORTED → end CANCELLED; (4) a plain `~/check_held` (F11.1) before leaving for the deposit point and again before opening the gripper; a lost sock ends the mission as failed, not as success | new FSM tests for the four cases pass, the 33 existing ones still pass |
| F12.4 | User, roaming rules: set the deposit point (second click), send a fetch from the web UI | NAVIGATE → SEARCH → PICK → DEPOSIT completes; the sock is released at the deposit point |

- **Bound and stop rule for F12.2 / F12.3:** at most two working sessions and about 200 changed lines in `jetank_mission`. Stop and switch to the fallback if the clone fails, if the hardware launch needs a structural rewrite, or if the cap is exceeded.
- **Fallback (only by the stop rule):** a minimal drop — a `release` service on `mobile_grasp_coordinator` that opens the gripper at the current pose — in jetank_manipulation; and remove `<exec_depend>jetank_mission</exec_depend>` from `jetank_web_control/package.xml`.
- **Verify = definition of done 4, a pre-registered demonstration like F11 (D13):** freeze the config hashes, the five sock positions, the deposit mark (taped), the socks, the floor and the pack voltage in the log first. Five consecutive missions, none dropped → **at least 3 of 5 complete** with the sock deposited within 0.5 m of the taped mark, and every failed one ends in a clean abort: base stopped, arm parked, status reported as failed or cancelled, never as success. A rail dropout voids the block. **Fault injection, each ending in a clean abort:** blocked goal, no sock, sock removed before DEPOSIT, Stop in each state (NAVIGATE, SEARCH, PICK, DEPOSIT). If the stop rule sent F12 to the fallback, the criterion is 7 of 10 pick-then-release instead.
- **Rollback:** remove `src/jetank_mission` and rebuild; the web UI then reports `mission_unavailable` as today.
- **User:** yes. **F0:** required.

---

### F13 — IMU mount rotation in the URDF (B7) — user-reviewed

Part of the accepted request ("every package working"), so this is a fix phase, not an optional warning. Nothing consumes `/imu/data_raw` today, but it is required before F7b, and it clears check row 9.4, which definition of done 1 requires (0 WARN). The camera part of the robot model is the user's to change (recorded 2026-06-28), so the agent prepares the edit and the user reviews the diff before it is committed.

| Step | Action | Pass |
|------|--------|------|
| F13.0 | Fix the camera tilt as a recorded servo-5 tick (`servo_probe.py --watch`; the pick tilt of F11 if already chosen) and write it in the log | One tick value; F13 is re-run whenever that tick changes |
| F13.1 | User, robot still on a level surface, camera at the F13.0 tick: tests 9.3–9.5 (level, nose-down, left-side-down, turn counter-clockwise by hand) while echoing `/imu/data_raw` | Table of which sensor axis points up, forward, left |
| F13.2 | Checker change (checker unit, own commit, **before** the URDF edit). Row 9.4 cannot pass through the URDF change today: it reads the largest axis of raw `/imu/data_raw` (`robot_check_ros.py:78-86`), which no URDF edit alters. New row logic: rotate the mean acceleration through TF `imu_link → base_footprint` and PASS within 10° of +Z | **Negative control:** with `rpy` still `0 0 0` the new row still WARNs (recorded with hashes) |
| F13.3 | `jetank_description/urdf/components/imu.xacro`: add an `rpy` macro parameter (default `0 0 0`); `urdf/jetank_ros2_control.urdf.xacro:77`: pass the rotation derived from F13.1 | `xacro` renders; user has reviewed the two-line diff |
| F13.4 | `pixi run build`, `pixi run check` | Row 9.4 PASS (gravity within 10° of +Z in `base_footprint`), 9.3 PASS |

- **Caveat written into the xacro comment:** the IMU is on the camera module, which tilts with servo 5, while the model fixes `imu_link` to `camera_link`; the rotation is correct only at the servo-5 tick recorded in F13.0.
- **Rollback:** `git revert` in jetank_description. **Sim impact:** the sim IMU plugin uses the same link; the workstation run in F14 checks that the simulated gravity still reads +z, otherwise the `rpy` becomes a hardware-only xacro argument.
- **User:** yes (tilt test and review). **F0:** not needed.

---

### F14 — Sim regression, merge, push, vault

State today: four repositories sit on the unmerged `feature/sim2real-hardware-bringup` (jetank_ros_main is 20 commits ahead of `main`), every changed repository gets `fix/real-robot-bringup-2026-11` (D9), and `jetank.repos` pins `main` — so a fresh clone would get none of this work until it is merged.

| Step | Action | Pass |
|------|--------|------|
| F14.0 | Early sim run, right after wave 5 (all code units in, before any hardware tuning): workstation `pixi install` (new lock), `pixi run -e dev gazebo` on a domain other than the robot's. The sim pick 5 times on the base branches versus 5 times on the fix branches | Same number of successful picks on both (or better on the fix branches), and these explicit asserts on the fix branches: (a) `cmd_vel_bridge` default order unchanged — manip still beats teleop with `teleop_overrides` false and no hold-off; (b) sim Nav2 loads the unchanged `nav2_params.yaml` and `slam_toolbox.yaml` (the hardware values are separate files); (c) `ros2_control.xacro` renders for the sim and the new parameters are ignored there; (d) detector and `capture_frames` run with their defaults (raw input); (e) `grasp_server` defaults: no held check, no `require_gripper`, the sim gripper action name; (f) IMU `rpy`: simulated gravity still reads +Z. Failures are fixed before wave 6 |
| F14.1 | Confirmation run (repeat of F14.0 with the final branches). Workstation (linux-64, `-e dev`): pull the fix branches, `pixi run -e dev gazebo` and the sim pick (`sim_demo` / `mobile_grasp.launch.py`) | The F14.0 pass list (a)–(f) again |
| F14.2 | Per repository, user reviews: merge `fix/real-robot-bringup-2026-11` into its base branch, then that into `main` (D14), push | `git status` clean, `git log origin/main` contains the phase commits |
| F14.3 | `jetank.repos`: confirm every entry (including `jetank_mission`) points at a branch that contains the work | a fresh `vcs import` on the workstation builds 11 packages |
| F14.4 | Vault: correct `05-Wiki/synthesis/jetank/jetank-arm-servo-chain.md` (stale: says `JetankSerialHardware` has no source) and record the F0 root cause in `jetank-hardware-peripherals.md` (its open question Q2); update `PIXI.md` and `docs/hardware-bringup-fetch-sock.md` where they still say the camera runs in pixi; the workspace `CLAUDE.md` (still lists `pixi run stereo-camera` and an in-pixi camera as canonical) and `REMOTE_SIMULATION_GUIDE.md` (shared domain 42) | pages updated (user or the second-brain workflow) |

- **Rollback:** before F14.2 nothing is merged; after it, `git revert -m 1 <merge>` per repository.
- **User:** yes.

---

### What gets each definition-of-done item to green

| Done item | Phases that must pass |
|-----------|-----------------------|
| 1. `check --motion` 0 FAIL, 0 WARN, required rows PASS; `pixi run test` 0 failures | F-1 (5.0, clean exit), F0 (2.5), F1 (B2, B4, xmllint), F2 (5a.2, 5a.3, 5a.5, zero-command), F3 (3b.3, 4.2), F4 (spin strength), F6 (B3, 6.1, 6.4), F10.3 (14.2), F13 (9.4) |
| 2. Web drives base and arm | F-1, F0, F2, F3, F4, F5 — closed by the `estop-web-verify` unit (F5 hardware verify: stop path on the floor, turn in place, Grab 3 of 3) |
| 3. SLAM map + Nav2 goals | F-1, F2, F4, F5.2, F5.6, F7, F8 (no F0: always `hardware:=mock`) |
| 4. Sock pick and drop | all of the above + F6, F9, F10, F11, F12 |
| Whole request, not a done item | F14 (merge, push, sim regression) |

Remaining WARNs after the plan: none expected — IMU gravity axis is fixed in F13, B3 becomes PASS in F6.6, spin strength becomes PASS in F4.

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
| D3 | Write a torque limit to the gripper servo, and its value | Superseded 2026-11-28: the SCS15 has no RAM torque limit (register 48 is the EEPROM lock). Replaced by software stall relief (F3.3); the EEPROM option is D16. |
| D4 | `max_duty` cap for the tracks | 0.7 |
| D5 | Is Grab enough as "move the arm from the web UI", or add named-pose and gripper buttons | **decided: Grab only** |
| D6 | Detector input: compressed raw-left (planned), compressed rectified-left, or raw via a camera launch argument | raw-left compressed unless the F9.0 gate measures > 3 px offset, then rectified-left compressed for both the web stream and the detector |
| D7 | Detector runtime: pixi `detect` env on CPU or GPU, or system ROS with JetPack torch | measure in F6.7, then decide |
| D8 | Fix the IMU frame in the URDF now (touches the camera/IMU part of the model) or leave the WARN | Changed: the IMU rotation is a real phase (F13), prepared by the agent and reviewed by the user before commit. |
| D9 | Branch for the fix work | **decided: new `fix/real-robot-bringup-2026-11` in each changed repository** |
| D10 | Restore `jetank_mission` (full mission) or the minimal in-place drop | **decided: clone (remote reachable)** |
| D11 | Power mode 15 W versus 25 W for the pick stack on battery | 15 W until a measurement says otherwise |
| D12 | Battery / servo-rail telemetry node (INA219 + servo voltage) to catch the next dropout early | Settled: servo rail on `/diagnostics` (F3.6), pack voltage on `/battery_state`, `/diagnostics` and the web bar (F5.7). |
| D13 | Acceptance: pick ≥ 7 of 10 (F11), mission ≥ 3 of 5 with clean aborts (F12) — reported as pre-registered demonstrations (protocol in F11 / F12), not as reliability figures | **decided 2026-11-28** |
| D14 | F14 merge target: fix branch → base branch → `main` and push, after the sim run | **decided 2026-11-28** |
| D15 | F5.6a supersedes the 2026-06-26 contract "Nav2 owns `/cmd_vel` on hardware": Nav2 moves to `/cmd_vel_nav` behind the bridge, teleop overrides approach and Nav2, web Stop requests the single e-stop latch at `robot_controller` via `/e_stop_request` (F5.6b), with neutral-before-go after release | **decided 2026-11-28** |
| D16 | Only if F0.8 shows the rail collapsing even with stall relief: write EEPROM max torque (16–17) on servo 4, and/or a goal speed (46–47) for all servos — addresses from memory until F3.0. If ever used: gripper goal speed ≥ 300 ticks/s, arm ≥ 1.5 × max joint velocity × ticks_per_rad, and write 0 to goal time 44–45 (from memory) | OPEN — default: not written; goal speed only after F3.0 verifies the address |
| D17 | Held check cannot see a single sock layer thinner than about 2 mm: accept the roughly 2 mm limit | **decided 2026-11-28** |
| D18 | Battery policy for untethered phases: start gate ≥ 11.4 V at rest. First two untethered sessions: **log only**, no automatic stop above 10.0 V. After that: warning at 10.5 V, soft stop at 10.2 V (raised once per Release), hard stop at 9.9 V for 5 s | **decided 2026-11-28** |
| D19 | Go / no-go after F4 (two-tier gate in F4): try the lower PWM frequency first, then the remaining options in order — breakaway kick tuning, pulsed slow drive (new work), accept and raise Nav2 / approach limits | **decided 2026-11-28** |
| D20 | E-stop design: single e-stop latch at `robot_controller` (`/e_stop_request` → `/e_stop`), one bit per source. "Release needs neutral first": after a release the base stays stopped until `/cmd_vel` has been neutral — an explicit zero Twist or no message for ≥ 0.5 s | **decided 2026-11-28** |
| D21 | Automatic battery stop as part of the D18 policy: soft stop at 10.2 V, hard stop at 9.9 V for 5 s, none during the two log-only sessions (the Jetson keeps running; only motion stops) | **decided 2026-11-28** |
| D22 | Arm joint stall flag (S1–S3): warn only | **decided 2026-11-28** |

### Residual review findings

Items that could not be closed on paper; each stays an open item in its phase.

- F0 / F3.0: from-memory facts awaiting F3.0 or a data sheet: registers 5–8, 16–17, 21, 26–27, 44–48, the meaning of 60–61, 66, 69–70; SCS15 stall current; SY8286 behaviour; the PCA9685 all-off register (F-1.2).
- F1: a `web_bind` parameter for the web server is optional and not planned.
- F3: SYNC WRITE at register 42 is not planned.
- F3.6: arm joints S1–S3 have no stall relief, only a flag (D22).
- F3.7: the result may remove the `/controller_manager/…` override; changing `moveit_bringup.launch.py` is a follow-up decision.
- F4 / F2.2: the two-mode duty rule is unproven for arcs until F4.9.
- F4 gate: pulsed slow drive exists only as a D19 option; if the base is too coarse there is no ready fix.
- F5.6: no hardware e-stop for the arm; its only stop is trajectory cancel and the power cut.
- F6: the `raw_mode` camera launch argument is a follow-up; `test_cameras` stays raw-only until then.
- F8: an optional collision_monitor is not planned; near-zero inner-track arcs are mitigated by the rotation shim, not eliminated.
- Rules: the battery runtime figure comes after two logged sessions.
- F11.1: a single sock layer under about 2 mm stays undetectable (accepted, D17).

## Execution Shape

```yaml
execution_shape:
  mutex:
    - name: workspace-build
      rule: one colcon / `pixi run build*` / `pixi run test` at a time for the whole workspace (shared build/, install/, log/); executors take turns, the orchestrator runs the final build of each wave
    - name: robot
      # check uses domain 87; real stacks use domain 42
      rule: one `pixi run check`, hardware launch or servo_probe run at a time (one robot, port 8080, I2C bus 7, /dev/ttyTHS1); only the orchestrator or the user starts them, never two executors
  # Files written by more than one unit are serialised by depends_on; each unit
  # commits its own change separately:
  #   pixi.toml — owned by workspace-env (not in git: back up pixi.toml + pixi.lock first; every `pixi install` / pixi.toml / lock edit holds BOTH mutexes); odom-fusion edits after it
  #   robot_controller.cpp, motor.cpp, motor.hpp, jetank_motor_control/CMakeLists.txt — owned by motor-control;
  #     hotfix writes them first (F-1), motor-control next (F2.1a, F2.1b, F2.2+F2.3, then F3.x), base-estop last
  #     (F5.6b, F5.7), odom-fusion's publish_odom_tf line after that
  #   jetank_motor_control/package.xml — owned by motor-control (F3.6 diagnostic_msgs); base-estop adds sensor_msgs after it (F5.7)
  #   base_approach_node.py, test_base_control.py — owned by manipulation-hw; hotfix writes them first (F-1.3)
  #   mobile_grasp_hw.launch.py, robot_hw.launch.py, hw_teleop.launch.py — ros-main-launch only (F1.2, F5.1, F5.6a,
  #     F6.5, F11.3 as separate commits); odom-fusion's enable_ekf wiring in robot_hw.launch.py goes through it
  #   grasp_server.py — manipulation-hw only (F5.4, F5.6c, F11.1 as separate commits)
  #   web_control_node.py + static/ — web-control only (F1.6, F5.6a and F5.7 separate commits)
  #   cmd_vel_bridge.py — web-control only (F1.1 and F5.6a separate commits)
  #   nav2_bringup.launch.py, slam.launch.py — nav-launch only (cmd_vel_topic, params_file, slam_params_file arguments)
  #   ros2_control.xacro — owned by gripper-calibration; motor-control's stall_relief_ticks parameter (F3.3) is
  #     committed first, the calibration values later (F3.1 arm scale, F3.4)
  #   mobile_grasp_hw.yaml — manipulation-hw creates it, pick-pipeline tunes it later
  #   robot_check.py / robot_check_ros.py — checker only (F2.4, F6.6, F13.2, estop case; one commit per changed row)
  #   nav2_params_hw.yaml, slam_toolbox_hw.yaml — nav-config only; created in wave 7 with the F4 values, F8 tuning
  #     continues in the same unit after the map
  #   unified.launch.py — owned by nobody: it is not edited in this plan
  shared_writes:
    - src/jetank_ros_main/plans/sim2real-test-plan.md   # orchestrator only; units report results, orchestrator appends log rows
  checker_rule: >
    robot_check.py / robot_check_ros.py are the judge. They are edited only by the
    checker unit, in wave 5, each change its own commit, and only after the code it
    judges has been run against the UNCHANGED checker and that result recorded
    (unit base-old-checker-run). Every changed row has a negative control run
    recorded; every recorded run logs the checker blob hash and all repository HEADs.
  git_rule: >
    Each executor commits only paths its unit owns, in that path's repository; one
    committing unit per repository per wave (units sharing a repository in a wave
    hand their commits to the orchestrator in order); the orchestrator commits
    plan-file changes after the wave joins. Nobody runs `git add -A`.
  units:
    - id: hotfix
      phase: F-1
      assignee: implementation-executor
      depends_on: []
      # first writer of robot_controller.cpp, motor.cpp, motor.hpp, CMakeLists.txt (owned by motor-control) and of
      # base_approach_node.py, test_base_control.py (owned by manipulation-hw); those units depend_on hotfix
      owns_files:
        - src/jetank_motor_control/include/jetank_motor_control/cmd_sanitize.hpp
        - src/jetank_motor_control/test/test_cmd_sanitize.cpp
        - src/jetank_ros_main/tools/pca9685-alloff.service
        - src/jetank_ros_main/launch/motor_controller.launch.py
    - id: servo-power-diagnose
      phase: [F0.0, F0.1, F0.2, F0.3, F0.4, F0.5, F0.6]   # history, baseline, dead-state measurement, power cycle, rail checks, isolation
      assignee: user
      depends_on: []
      owns_files: []
    - id: hotfix-verify
      phase: F-1                        # the verify block of F-1 (tty, tracks off the ground)
      assignee: user
      depends_on: [hotfix]
      owns_files: []
    - id: servo-tools
      phase: [F1.5, F4]                 # F4: the staircase tool only
      assignee: implementation-executor
      depends_on: [hotfix]
      owns_files:
        - src/jetank_ros_main/tools/servo_probe.py
        - src/jetank_ros_main/tools/base_staircase.py
    - id: web-control
      phase: [F1.1, F1.6, F5.2, F5.6a, F5.7]   # F1.6: Origin / content-type check; F5.7: web status bar part
      assignee: implementation-executor
      depends_on: [hotfix]
      owns_files:
        - src/jetank_web_control/jetank_web_control/cmd_vel_bridge.py
        - src/jetank_web_control/test/test_cmd_vel_bridge.py
        - src/jetank_web_control/launch/web_control.launch.py
        - src/jetank_web_control/jetank_web_control/web_control_node.py
        - src/jetank_web_control/static/index.html
        - src/jetank_web_control/static/app.js
        - src/jetank_web_control/test/test_web_security.py
    - id: ros-main-launch
      phase: [F1.2, F5.1, F5.6a, F6.1, F6.5, F11.3]   # F5.6a: hw_teleop.launch.py
      assignee: implementation-executor
      depends_on: [hotfix]
      owns_files:
        - src/jetank_ros_main/launch/mobile_grasp_hw.launch.py
        - src/jetank_ros_main/launch/robot_hw.launch.py
        - src/jetank_ros_main/launch/hw_teleop.launch.py
        - src/jetank_ros_main/launch/detector_hw.launch.py
        - src/jetank_ros_main/tools/camera_sys.sh
        - src/jetank_ros_main/config/topics.yaml        # only if the F9.0 gate picks the rectified stream
    - id: motor-control
      # one unit for the whole package, so CMakeLists.txt and package.xml have one owner;
      # commit groups in this order: F2.1a, F2.1b, F2.2+F2.3, then F3.x (F3.2 includes servo_bus_supervisor)
      phase: [F2.1a, F2.1b, F2.2, F2.3, F3.2, F3.3, F3.6]
      assignee: implementation-executor
      depends_on: [hotfix]
      owns_files:
        - src/jetank_motor_control/src/motor/motor.cpp
        - src/jetank_motor_control/include/motor.hpp
        - src/jetank_motor_control/include/jetank_motor_control/duty_map.hpp
        - src/jetank_motor_control/src/motor/robot_controller.cpp
        - src/jetank_motor_control/test/test_duty_map.cpp
        - src/jetank_motor_control/CMakeLists.txt
        - src/jetank_motor_control/package.xml
        - src/jetank_motor_control/src/hardware/jetank_serial_hardware.cpp
        - src/jetank_motor_control/include/jetank_motor_control/jetank_serial_hardware.hpp
        - src/jetank_motor_control/src/hardware/feetech_bus.cpp
        - src/jetank_motor_control/include/jetank_motor_control/feetech_bus.hpp
        - src/jetank_motor_control/include/jetank_motor_control/servo_health.hpp
        - src/jetank_motor_control/include/jetank_motor_control/stall_relief.hpp
        - src/jetank_motor_control/test/test_servo_health.cpp
        - src/jetank_motor_control/test/test_stall_relief.cpp
        - src/jetank_motor_control/src/hardware/servo_bus_supervisor.cpp
    - id: lint-offline
      phase: F1.4
      assignee: implementation-executor
      depends_on: []
      owns_files:
        - src/jetank_navigation/CMakeLists.txt
        - src/jetank_description/CMakeLists.txt
        - src/jetank_simulation/CMakeLists.txt
        - src/jetank_perception/CMakeLists.txt
    - id: nav-launch
      phase: [F5.6a, F7, F8]            # cmd_vel_topic (F5.6a); slam_params_file / params_file arguments (F7, F8)
      assignee: implementation-executor
      depends_on: []
      owns_files:
        - src/jetank_navigation/launch/nav2_bringup.launch.py
        - src/jetank_navigation/launch/slam.launch.py
    - id: detection-input
      phase: F6.3
      assignee: implementation-executor
      depends_on: []
      owns_files:
        - src/jetank_detection/jetank_detection/sock_detector_node.py
        - src/jetank_detection/jetank_detection/capture_frames.py
        - src/jetank_detection/launch/detect.launch.py
        - src/jetank_detection/test/test_logic.py
    - id: manipulation-hw
      phase: [F5.4, F5.6c, F11.1, F11.2]
      assignee: implementation-executor
      depends_on: [hotfix]
      owns_files:
        - src/jetank_manipulation/jetank_manipulation/grasp_server.py
        - src/jetank_manipulation/jetank_manipulation/base_approach_node.py
        - src/jetank_manipulation/jetank_manipulation/mobile_grasp_coordinator.py
        - src/jetank_manipulation/config/mobile_grasp_hw.yaml
        - src/jetank_manipulation/test/test_grasp_pose.py
        - src/jetank_manipulation/test/test_base_control.py
    - id: base-old-checker-run
      phase: F2                         # F2 verify with the UNCHANGED checker, recorded with hashes
      assignee: user
      depends_on: [motor-control, hotfix-verify]
      owns_files: []
    - id: workspace-env
      # every `pixi install` / pixi.toml / pixi.lock edit holds BOTH mutexes
      phase: [F5.5, F6.2, F6.7]
      assignee: implementation-executor
      depends_on: [ros-main-launch, detection-input]
      owns_files:
        - pixi.toml
        - pixi.lock
    - id: servo-power-stall-test
      phase: [F0.7, F0.8, F0.9, F0.10]   # probe-based steps: wiggle, stall reproduction, hold, 30-minute soak
      assignee: user
      depends_on: [servo-power-diagnose, servo-tools]
      owns_files:
        # artifact outside the workspace (not a repo file): ~/jetank_checks/servo-hold.json   # one file per run: servo-hold-<stamp>.json, servo-soak-<stamp>.json
    - id: base-estop
      phase: [F5.6b, F5.7]              # F5.7: driver part (Ina219 reader, battery policy)
      assignee: implementation-executor
      depends_on: [base-old-checker-run]
      # integrates into robot_controller.cpp, CMakeLists.txt and package.xml (motor-control's files) after
      # motor-control's commits; serialised by depends_on
      owns_files:
        - src/jetank_motor_control/include/jetank_motor_control/estop_latch.hpp
        - src/jetank_motor_control/include/jetank_motor_control/ina219.hpp
        - src/jetank_motor_control/test/test_estop_latch.cpp
    - id: checker
      phase: [F2.4, F6.6, F13]          # F13: row 9.4 (F13.2) only; plus the estop motion case and the done-1 rows
      assignee: implementation-executor
      depends_on: [base-old-checker-run, base-estop, detection-input, ros-main-launch]   # old checker run first, see checker_rule
      owns_files:
        - src/jetank_ros_main/tools/robot_check.py
        - src/jetank_ros_main/tools/robot_check_ros.py
    - id: base-calibration
      phase: F4
      assignee: user            # executor applies the measured values
      depends_on: [checker, servo-tools]
      owns_files:
        - src/jetank_motor_control/config/motor_params.yaml
    - id: gripper-calibration
      phase: [F3.0, F3.1, F3.4, F3.5, F3.7]
      assignee: user            # executor applies the measured values
      depends_on: [servo-power-stall-test, motor-control]
      # NOT owned: src/jetank_moveit_config/launch/moveit_bringup.launch.py — changing it after F3.7 is a follow-up decision (residual list)
      owns_files:
        - src/jetank_motor_control/config/ros2_control.xacro
        - src/jetank_motor_control/config/controllers/gripper_controller.yaml
    - id: imu-frame
      phase: F13
      assignee: user            # executor prepares the diff, user reviews before commit
      depends_on: [checker, lint-offline]
      owns_files:
        - src/jetank_description/urdf/components/imu.xacro
        - src/jetank_description/urdf/jetank_ros2_control.urdf.xacro
    - id: sock-model
      phase: [F9, F10]
      assignee: user
      depends_on: [workspace-env, ros-main-launch, detection-input]
      owns_files:
        # artifact outside the workspace (not a repo file): ~/datasets/detection/
        # artifact outside the workspace (not a repo file): ~/datasets/detection_test/
        # artifact outside the workspace (not a repo file): ~/models/sock_real.pt and ~/models/sock_real.json
    - id: estop-web-verify
      phase: F5                         # F5 hardware verify: stop path on the floor, done item 2 (the Grab half needs gripper-calibration)
      assignee: user
      depends_on: [web-control, ros-main-launch, base-estop, manipulation-hw, nav-launch, base-calibration, gripper-calibration]
      owns_files: []
    - id: nav-config
      phase: [F7, F8]                   # F7: the slam hw file only; F8 tuning continues in this unit after the map
      assignee: user            # executor edits, user drives
      depends_on: [base-calibration, nav-launch]
      owns_files:
        - src/jetank_navigation/config/nav2/nav2_params_hw.yaml
        - src/jetank_navigation/config/slam/slam_toolbox_hw.yaml
    - id: map
      phase: F7
      assignee: user
      depends_on: [estop-web-verify, workspace-env, nav-config]
      owns_files:
        # artifact outside the workspace (not a repo file): ~/maps/jetank_map.yaml
        # artifact outside the workspace (not a repo file): ~/maps/jetank_map.pgm
    - id: odom-fusion
      phase: F7b
      conditional: only if F7.2 fails twice or F8 localisation fails after F8.2
      assignee: implementation-executor
      depends_on: [map, imu-frame, workspace-env, motor-control, ros-main-launch]
      owns_files:
        - src/jetank_navigation/config/ekf.yaml
        # plus one-line edits, each through its owning unit: pixi.toml, robot_controller.cpp, robot_hw.launch.py
    - id: pick-pipeline
      phase: F11
      assignee: user            # executor tunes mobile_grasp_hw.yaml (shared write), user runs motion
      depends_on: [estop-web-verify, servo-power-stall-test, gripper-calibration, base-calibration, sock-model, manipulation-hw]
      owns_files:
        # conditional: src/jetank_moveit_config/config/jetank.srdf (grasp_reach) if the F11 floor-clearance check fails
        - src/jetank_moveit_config/config/jetank.srdf
    - id: mission
      phase: F12
      assignee: user            # clone needs the user's key; executor audits and fixes within the F12 bound
      depends_on: [pick-pipeline, map]
      owns_files:
        - src/jetank_mission
        - src/jetank_web_control/package.xml                    # only in the stop-rule fallback
    - id: merge
      phase: [F14.0, F14.1, F14.2, F14.3, F14.4]   # F14.0 runs early, right after wave 5 (see the comment in waves); the rest in wave 11
      assignee: user
      depends_on: [mission, imu-frame]
      owns_files:
        - src/jetank_ros_main/jetank.repos
        - PIXI.md
        - CLAUDE.md
        - REMOTE_SIMULATION_GUIDE.md                             # workspace root; shared-domain-42 advice corrected in F14.4
        - src/jetank_ros_main/docs/hardware-bringup-fetch-sock.md
  waves:
    - [hotfix, servo-power-diagnose]                                   # wave 1: hotfix is executed before any other code unit
    # wave 2: code units write in parallel, builds and checks serialised by the mutexes; hotfix-verify at the tty
    - [hotfix-verify, servo-tools, web-control, ros-main-launch, motor-control, lint-offline, nav-launch, detection-input, manipulation-hw]
    - [base-old-checker-run, workspace-env, servo-power-stall-test]    # wave 3
    - [base-estop]                                                     # wave 4
    - [checker]                                                        # wave 5
    # after wave 5: early workstation sim run F14.0 before wave 6
    - [base-calibration, gripper-calibration, imu-frame, sock-model]   # wave 6: user at the robot
    # wave 7: nav-config creates the hw files with the F4 values; its F8 tuning continues after the map (wave 8)
    - [nav-config, estop-web-verify]
    - [map]                                                            # wave 8
    - [odom-fusion, pick-pipeline]                                     # wave 9: odom-fusion only if its condition is met
    - [mission]                                                        # wave 10
    - [merge]                                                          # wave 11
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

The user wants the robot functioning first; the edge-case checks below are deferred, not dropped. Run them before any roaming phase (F4 floor, F7, F8, F11, F12).

| Ref | Check | How |
|-----|-------|-----|
| F-1.1 | Ctrl-C while the tracks drive stops them | motor_controller on domain 87 + `ros2 topic pub -r 10 /cmd_vel … x: 0.4`, Ctrl-C the launch → stop; `check --no-ros` row 5.0 PASS |
| F-1.2 | `kill -9` of robot_controller turns outputs off | `pkill -9 -f robot_controller` mid-burst → stop, `pca9685_alloff` in the log |
| F-1.3 | NaN command does not move the tracks | `ros2 topic pub --once /cmd_vel … {linear: {x: .nan}}` → no motion, warning |
| F-1.2 | Boot-time all-off service | `sudo` install of `tools/pca9685-alloff.service` |
| F0.2–F0.10 | Servo-rail root cause | dead-state meter readings before a power cycle, stall reproduction, 5-min hold, 30-min soak (`servo_probe.py`) |
| F2 | Negative control for the new 5a.3 row; 12/12 watchdog runs | after F2.4 |
| F3 | Loss test (unplug servo bus → fault, e-stop, controllers inactive, no jump after relaunch), pull test, 60 s hold on a sock, `/joint_states` 50 Hz | after F0 |
| F3.0 | Register dump + servo-5 torque/goal experiment | `servo_probe.py --dump` |

## Servo status — 2026-11-28 15:42 (servos DOWN, work continues without them)

After a Jetson reboot (15:40; the driver board stays powered, so the servo rail was not power-cycled): `servo_probe.py --watch` → 0/5 servos answer, pack 12.59 V, shunt ≈ 0 mV (the servo rail draws nothing). Earlier the same day servo 2 answered intermittently at exactly 4.3 V — most likely back-fed through the 5 V data line, not a sagging rail. Conclusion: the servo rail is OFF (SY8286 buck, its enable, a fuse/switch, or the servo power cable). Not fixed yet; next physical step: full power-off with the main switch, then a meter on servo VCC–GND. Phases that need the servos (F0 exit, F3 hardware verify and calibration, F5 arm verify, F11, F12) wait; everything else continues.
