# F4 precise base calibration, automated on the robot

Date: 2026-12-18. Session: 20261218-102530-f4-speed-calibration-plan. Mode: implementation. Lane: full.
Workspace: `/home/koen/workspaces/ros2_ws` (pixi). All repos on branch `fix/real-robot-bringup-2026-11`.
This file is a plan only. No code is changed and no hardware is touched by writing it.
Revision 4: critic rounds 1 and 2 and the 5-reviewer panel are applied in the sections below (no separate amendments list).

Sources: `robustness-followup-plan.md` section 4 (F4.1–F4.11 and the two-tier gate, lines 233-278) and `sim2real-test-plan.md` F4 (lines 522-543). This plan replaces both for execution. Step ids F4.1–F4.9 are kept. F4.9 arcs, F4.10 and F4.11 stay in the follow-up plan (user decision U8).

## Goal

Commands on the real robot must mean real m/s and rad/s.

1. Measure the base on the floor: breakaway duties, the straight and spin speed lines, the slowest sustained duties and speeds, and straightness.
2. Do the measuring **automatically**: one tool drives the staircases itself, measures with the IMU gyro and the lidar (no tape, no stopwatch), fits the values and writes a proposed `motor_params.yaml` block and a log.
3. Write the calibrated values, set `odom_linear_scale` back to 1.0 in the same commit, and prove the result with the acceptance runs.
4. Answer the go / no-go gate for F7 / F8 (v_min, w_min).

## Rules for every unit

- **No agent starts motion.** Every motion run is started by the user, at a terminal, with a typed `yes`. The user stays within two steps of the robot.
- **Floor only.** The robot is never driven by this tool on a table or bench.
- Code units do not launch ROS nodes that touch hardware, do not start `robot_controller`, and do not use hardware-test MCP tools. Their acceptance runs on synthetic data, on imported launch helpers, and (one test) on a private ROS domain with an injected topic name that no robot node uses.
- **Never execute a scratch-built `robot_controller`**: its constructor writes the PCA9685 (`robot_controller.cpp:182-196`).
- Run everything through pixi from the workspace root (`~/.pixi/bin/pixi run ...`). No colcon build is needed for the code units.
- New Python follows the style of `tools/servo_probe.py` and `tools/robot_check.py`: shebang, module docstring with a Safety section, `argparse`, typed-`yes` helper that refuses without a TTY, JSON output under `~/jetank_checks`. No syntax newer than Python 3.10 (`/usr/bin/python3` must run `--help`, `selftest` and `fit`). Log files are read with `json.loads` only.
- Every code unit ends with the package lint tests: `cd src/jetank_ros_main && ~/.pixi/bin/pixi run -q python -m pytest test/test_flake8.py test/test_pep257.py -q` → `2 passed`.
- Tests never block on real time: loops are tested with a fake `io` and a fake clock.
- No commits inside a unit. Commits happen after the join, one repo at a time, no push.
- Temporary files only under `.agent-state/20261218-102530-f4-speed-calibration-plan/scratch/<unit-id>/`.
- `motor_params.yaml` is installed as a symlink and is live at the next node start. Only the hardware unit edits it, and only in step F4.8.
- `pixi.toml` is not edited.
- Do not edit `sim2real-test-plan.md` or `robustness-followup-plan.md` inside a unit. The orchestrator adds the link line and the log at the join.

## Prerequisite (done separately, user decision U7)

The all-off handler in `launch/motor_controller.launch.py` calls `i2cset` by name. `i2cset` is in `/usr/sbin`, which `bringup.sh:32` leaves off `PATH`, so under `pixi run bringup` the handler failed ("NOT forced off"). Fixed 2026-12-18 in commit `9425083` (jetank_ros_main), outside this plan, by calling `/usr/sbin/i2cset`. This plan's calibration launch uses the same absolute path. Before visit 1: `grep -c '/usr/sbin/i2cset' src/jetank_ros_main/launch/motor_controller.launch.py` prints at least 1.

## Facts the plan rests on

| Fact | Source |
|---|---|
| Current first-guess values: `track_width` 0.11, `max_linear_velocity` 1.0, `max_angular_velocity` 2.0, `duty_intercept_straight` 0.3, `duty_intercept_spin` 0.5, floors 0, breakaway 0 / 0 ms, `max_duty` 0.8, `pwm_frequency` 1600, alphas 1.0, `odom_linear_scale` 0.11, `use_imu_yaw` true | `src/jetank_motor_control/config/motor_params.yaml:11-49` |
| `pwm_frequency` is clamped to 24–1526 Hz; the prescale is an integer | `duty_map.hpp:216-231`; yaml comment `motor_params.yaml:37` |
| Forward map: duty = i + (1 − i) × \|v_wheel\| / `max_linear_velocity`; desaturation cap v_cap = `max_linear_velocity` × (`max_duty` − i) / (1 − i); spin mode when \|v\| < 0.02 and the wheels turn opposite ways; a wheel speed below the floor gives duty 0 for that track; alpha multiplies the duty after the map | `duty_map.hpp:8-32`, `:152-200` |
| `pwm_frequency` and `breakaway_ms` are declared as int; all other map parameters as double | `robot_controller.cpp:57-78` |
| Breakaway kick: when a track starts from rest it gets max(kick duty, target), capped at `max_duty`, for `breakaway_ms` (0–1000) | `robot_controller.cpp:34`, `:386-418` |
| All parameters are read once in the constructor. There is no parameter callback. A changed value needs a node restart | `robot_controller.cpp:98-178` (whole file read) |
| The only launch that starts `robot_controller` passes the yaml and no overrides, with `respawn=True` | `launch/motor_controller.launch.py:23-32` |
| `/cmd_vel`: the newest message wins and is held until the 1 s watchdog, evaluated in the 50 Hz tick. The watchdog logs "No cmd_vel received for 1.0 s, motors stopped" | `robot_controller.cpp:30-31`, `:377-380`, `:467-474` |
| `/robot_controller/applied_duty` = [left, right, mode, kick], published on change and at 10 Hz | `robot_controller.cpp:504-519`; `duty_map.hpp:45-52` |
| Odometry linear speed = `cur_lin_vel_` × `odom_linear_scale`. `cur_lin_vel_` is the desaturated command, and zero for a floored or kicked track | `robot_controller.cpp:491-502`, `:594` |
| Odometry yaw rate comes from the gyro when calibrated and fresh, else from the command | `robot_controller.cpp:595-598`; `odom_yaw.hpp:146-160` |
| Zero-velocity hold: `/odom` yaw rate is forced to 0 only when stationary (both applied duties zero) for ≥ 0.5 s **and** \|gyro − bias\| < 0.03 rad/s | `robot_controller.cpp:489`; `odom_yaw.hpp:28`, `:34`, `:81-82`, `:156-158`, `:187-190` |
| `/battery_state`: 1 Hz, median of 5 samples, voltage and current; NaN and `present=false` when unknown | `robot_controller.cpp:40-41`, `:525-572` |
| IMU: `/imu/data_raw`, 100 Hz, reliable depth 10, raw chip axes in rad/s, no bias removal. Gyro range ±250 °/s = **±4.36 rad/s** | `icm20948_node.cpp:55`, `:76`, `:96`, `:225`, `:334-336` (lookup agent, this session) |
| IMU at rest: yaw-rate std 0.0024 rad/s (2026-12-06 capture). Calibration logged by `robot_controller`: bias (−0.002, 0.020, −0.002) rad/s, up (−0.004, −0.996, −0.094) | `slam-drift-imu-yaw-plan.md:38-40`; robot_controller logs `~/jetank_logs/bringup-20261206-144916` and `-150735` (orchestrator, this session) |
| The IMU sits at the end of the arm chain. Arm or camera movement reads as base rotation | `robustness-followup-plan.md:547`; `slam-drift-imu-yaw-plan.md:281` |
| Lidar: `rplidar_node` publishes `/scan_raw` (unfiltered). `scan_sector_filter` publishes `/scan` with −40..+40° (robot frame, 0 = forward) set to NaN | `jetank_navigation/launch/lidar.launch.py:25-42`; `scripts/scan_sector_filter.py:52`, `:61-63` (lookup agent) |
| The arm base returns at 8–12 cm between about −15 and +27° | `lidar.launch.py:38-39` |
| The laser is yawed 180° against the robot: laser angle 0 points backward. The lidar axis is 0.065 m behind the chassis centre. The chassis box is 0.15 m long, so its rear face is 0.010 m behind the lidar axis (the tracks may reach further: measured with a ruler in P2) | `jetank_description/urdf/components/lidar.xacro:34` (lookup agent); `jetank_ros2_control.urdf.xacro:50`, `:76-79` |
| Lidar scan rate 10 Hz, range 0.05–12 m: comment only in the config | `jetank_navigation/config/rplidar_c1m1.yaml:3-5` (lookup agent). Rate on the robot: 10 Hz measured in the live bring-up, 2026-12-06 (orchestrator session) |
| `pixi run bringup` starts camera, robot stack (which includes base, lidar, IMU, web) and detector on domain 42, detached, with `PATH=/usr/local/bin:/usr/bin:/bin:<pixi>`. It passes no launch arguments to the robot stack | `tools/bringup.sh:23`, `:31-34`, `:96-101`; `launch/robot_hw.launch.py:38-53`; `launch/unified.launch.py:310-366` |
| The web UI has **no Stop button for the base**. Its "Stop" only ends navigation | `web_control_node.py:1891-1922`, `:1235-1257` (lookup agent) |
| The browser sends a message every 100 ms while the input is non-zero, one zero when it returns to zero, and then nothing. **The Space key is therefore not a stop gesture**: after a joystick release the zero has already been sent, so Space sends nothing. Opening or reconnecting the page sends one zero | `jetank_web_control/static/app.js:8`, `:99`, `:109-115`, `:224`, `:245-247`, `:251` |
| The web node publishes one Twist per browser message, then a short zero burst, then nothing | `web_control_node.py:662-673`, `:1510-1521` (lookup agent) |
| Web limits: launch arguments `max_linear` 0.5 and `max_angular` 1.0, multiplied by the browser input (−1..1) and the speed slider (default 0.5). `unified.launch.py` passes only `web_port` and `image_topic`, so the defaults always apply on the robot | `jetank_web_control/launch/web_control.launch.py:49-50`, `:81-82`; `app.js:6`, `:242-243`; `launch/unified.launch.py:294-297` |
| sshd on the robot has `ClientAliveInterval` 0: a silent Wi-Fi loss does not close the session | `/etc/ssh/sshd_config:96-100` (critic round 2, this session) |
| Under rclpy's default signal handling a Ctrl-C shuts the context down first, and the tool's stop Twists are then not published (0 of 5, measured) | Testing reviewer, panel of this session. Pattern to copy: `tools/servo_probe.py:502`, `:522-535` |
| A launch `on_exit=Shutdown` on a node skips later `OnProcessExit` handlers such as the all-off | `launch/actions/execute_local.py:633-635` (sim-to-hardware reviewer, panel of this session) |
| **F2.4 (minimal form) is already implemented.** The checker reads `motor_params.yaml` and the reported applied duty. The line `TRACK_WIDTH, MAX_LIN, MAX_ANG = 0.11, 1.0, 2.0` no longer exists. The F2.4 row in `sim2real-test-plan.md:496` is stale | `tools/robot_check.py:90-92`, `:733-759`, `:782-795`, `:859-870`; commit `1b3965b` in jetank_ros_main (lookup agent, git log) |
| The checker's row 5a.5 does not know `odom_linear_scale`, the `max_duty` cap or the IMU yaw source | `robot_check.py:755-759`, `:859-870` |
| Odometry distance read 9.14 m on a 1 m drive (2026-12-06); `odom_linear_scale` 0.11 is the temporary patch | `motor_params.yaml:40-43`; commit `9d80ee1` in jetank_motor_control (lookup agent, git log) |
| Hand turn 90° read 88.4°; full spins read 368.4° CW and 357.5° CCW | Live `/odom` readings by the orchestrator, 2026-12-06 hardware checks 2 and 4 (bring-up log dir `~/jetank_logs/bringup-20261206-144916`); not written to a plan file. Step V1 measures it again |
| The robot curves slightly left when driving straight | User observation during the 2026-12-06 straight drive (`/odom` yaw +6.1° over 1 m with IMU yaw). F4.5 measures the direction and size |
| `breakaway_ms` 150 is a planned value, never measured | `robustness-followup-plan.md:264` |
| Sim track width is 0.14 m and is deliberately not unified with the hardware value | `robustness-followup-plan.md:274` (item cross-07) |
| Tools tests are loaded by file path with importlib | `test/test_robot_check_helpers.py:8-11`; `test/test_servo_probe.py:7-10` |

Derived, not yet measured:

- With `odom_linear_scale` 0.11 the real speed at 100 % duty is about 0.11 m/s (one run). Expect `max_linear_velocity` near 0.1 m/s, not 1.0. This is one reading: the probe run and the over-speed rule cover a much faster robot.
- Gyro scale error: about 3 %, from the two full-spin readings above (+2.3 % and −0.7 % against a floor mark). V1 measures it again.
- With scale 0.11, row 5a.5 forward / backward of `pixi run check --motion` should FAIL today: odom moves 0.4 × 0.11 × 1.5 = 0.066 m, the pass line is 0.30 m. UNVERIFIED on hardware.
- With `use_imu_yaw` true and the tracks off the ground, the gyro reads no rotation, so row 5a.5 turn left / right should FAIL whenever the check stack runs the IMU. UNVERIFIED on hardware.
- After F4.8 the web UI would hardly drive with today's limits: 1.0 rad/s × slider 0.5 = 0.5 rad/s is likely below the spin floor (duty 0).
- In a pure rotation the rear-wall distance seen by the lidar changes by up to 0.13 m (the lidar is 0.065 m off centre), and the blanked front sector hides the wall for part of the turn.
- Motor PWM at 100 Hz can alias into the 100 Hz gyro as a slow false yaw rate while the robot stands still.

## Decisions taken in this plan

1. **F2.4 is replaced by unit `check-odom`.** The original F2.4 change exists. What is still missing is listed in that unit.
2. **Stack for F4: a small calibration launch on domain 42**, not the bare node on domain 87. Reason: the gyro and lidar are needed, and the raw duty map and the PWM frequency need parameter overrides that `motor_controller.launch.py` cannot pass. The launch starts `robot_controller` + IMU + lidar + web UI. Stop the normal bring-up first.
3. **Raw duty map while measuring.** The launch overrides the map so that `linear.x` = duty and `angular.z` × (`track_width` / 2) = duty. The tool reads `track_width` and the raw-map keys from the node at preflight (no second copy of 0.055), checks the applied duty against the command and aborts on a mismatch.
4. **Publisher and recorder are one process, and there is one run loop for everything.** The loop lives in its own file (`base_loop.py`) and is written before the hardware gate, so the gate tests the same loop, warm-up, signal handling and stop-on-exit that later drive the robot. The motion unit adds schedules and sub-commands only.
5. **Own JSONL log with a frozen schema, not a rosbag.** Re-analysis and tests then need no rosbag plugin.
6. **Spin quantities come from `/imu/data_raw`**, projected on the gravity axis like `odom_yaw.hpp`, with the tool's own bias and up estimate taken at rest before every run. `/odom` yaw is not used for measuring.
7. **Straight quantities come from `/scan_raw`: perpendicular distance to a flat wall behind the robot** (line fit over the rear sector). Scan-to-scan ICP is rejected: more code, and no better on a plain wall.
8. **The tool writes a proposal only.** `motor_params.yaml` is edited in F4.8 after the user has seen the numbers.
9. **Acceptance for 90° is ±72–108°, signed** (20 %, robustness F4.9). It is stricter than, and inside, the requested 70–110°.
10. **A descending staircase ("sweep") gives the speed line and the sustained duty.** An ascending **probe** run comes first: it finds how fast the robot really is and where the sweep may start. A sweep is made of segments; each segment is its own run, gets the robot moving first (1 s above breakaway, not measured), then measures downward, then stops.
11. **Floors are set from the sustained duty, not from the measured speed**, with a margin for pack voltage. The measured v_min and w_min are kept for the gate and for Nav2.
12. **Straightness is trimmed by measurement rounds** (secant search on alpha, at most 3 rounds), before the sweeps.
13. **One typed `yes` per motion run; there is no chaining command.** The tool runs in a plain SSH shell, not in tmux, and owns its signal handling (rclpy's own handlers are switched off).
14. **In the calibration launch the web node gets `max_linear:=0.0 max_angular:=0.0`.** A touch of the joystick, the D-pad or an arrow key then publishes a zero Twist: the web page becomes a stop pad and cannot drive the raw map.
15. **A no-motion hardware gate comes before the motion code is written.**
16. **Web limits are set once in F4.8** through two pass-through launch arguments (U9). The tool prints the values to use.
17. **The numerics (`base_calib.py`) are frozen before the gate. The safety rules (`base_safety.py`) may change once after the gate**, if the gate shows that a rule does not fit the robot. The unit that owns both files is then reopened for that file only.

### User decisions (2026-12-18)

| # | Question | Decision |
|---|---|---|
| U1 | Stack | Calibration launch on domain 42 (decision 2); normal bring-up stopped first |
| U2 | Stop path without a web base Stop button | Enough for F4: foreign-`/cmd_vel` abort + Ctrl-C + 1 s watchdog + abort table. The motor-driver e-stop latch (F5.6b) stays in the follow-up plan |
| U3 | Auto return between straight runs | Yes: the tool reverses to the start distance itself; the abort table applies to the return drive |
| U4 | `max_duty` and PWM sweep | Keep `max_duty` 0.8 (revisit after F4.2); breakaway compared at 1526 / 254 / 100 Hz (D19) |
| U5 | Settled by the orchestrator from facts | F2.4 done (`1b3965b`, `robot_check.py:90-92`); 90° band 72–108°; `max_angular_velocity` capped at 4.0 rad/s (gyro ±250 °/s, `icm20948_node.cpp:55,225`); one line per mode, reverse as cross-check; file names `base_staircase.py` + `base_calib.py` |
| U6 | Panel findings (8 blockers and the advisories) | Apply all |
| U7 | All-off handler cannot find `i2cset` under `pixi run bringup` | Fixed now, separately, by the orchestrator (`/usr/sbin/i2cset`). This plan treats it as a prerequisite and uses the same path |
| U8 | Scope cuts | Accepted: no overshoot / pulse / arc code and no third visit (they move to the follow-up plan); no `auto` command; return drive at a fixed duty; one `measure` command for the hand measurements |
| U9 | Web limits after calibration | Two pass-through arguments in `unified.launch.py` (`web_max_linear`, `web_max_angular`, defaults 0.5 / 1.0); values set once in F4.8; no automatic reading of the yaml by a launch file |

### Open user decision

| # | Question | Recommended |
|---|---|---|
| N2 | If a sweep leaves less than 0.15 duty between its highest and lowest sustained step: raise `max_duty` to 0.9 for that sweep? | Decide at the robot, at the decision point in the procedure. Recommended order: 0.9 for the upper steps only, after 60 s of rest; if still too narrow, stop and go to the gate's D19 list. The 0.15 span rule itself cannot be waived |

## Measurement method

### Spin (gyro)

- Rest calibration before every run: 1 s of samples with the robot still. Accept when every gyro axis std < 0.01 rad/s and the accel norm is 8.5–11 m/s². bias = mean gyro, up = normalised mean accel (same rule as `odom_yaw.hpp` R4).
- Yaw rate = dot(gyro − bias, up). Positive = counter-clockwise seen from above.
- **"Moved" in a spin step = \|gyro-integrated yaw over the step\| ≥ 3°.** The mean of \|rate\| is never used (vibration would count as motion).
- Step rate = mean yaw rate over the last 60 % of the step. A step is valid only if the means of the two halves of that window agree within 10 % (near the stall: within 3 × the standard error).
- Saturation: any raw axis with \|value\| ≥ 4.2 rad/s. A saturated step is invalid and left out of the fit. Saturation for more than 0.3 s ends the run with a zero (the yaw integral is no longer valid for the heading-gated rule); the next run starts 0.05 lower.
- Expected accuracy: about 3 % (see "Derived"), checked in V1.
- **The arm and the camera tilt must be folded and strapped.** The servo rail is off, so the arm is limp and would shake the IMU.

### Straight (lidar wall distance)

- A flat wall is behind the robot: at least 2 m wide, with no skirting board, step or furniture at lidar height. The robot's rear points at the wall.
- Per scan: take the `/scan_raw` beams within ± 20° of straight back (laser angle 0 with the 180° mount, so the sector crosses the start and end of the range array; option `--laser-yaw-deg`, default 180) **and** within ± 0.35 m sideways of the lidar axis. Drop NaN, inf and ranges outside 0.15–3.0 m. Fit a line. Wall distance = perpendicular distance from the lidar axis to that line. Wall angle = angle of the line normal against straight back.
- A fit is valid with ≥ 20 points and RMS ≤ 0.015 m.
- Step speed = slope of a least-squares line through (scan stamp, wall distance) over the last 75 % of the step, **divided by cos(mean wall angle of the step)**. Same half-window validity rule as for spin.
- The wall angle must be within ± 10° before every straight run and after every return drive. Outside: the tool stops and asks the user to realign the robot.
- Expected accuracy, computed and UNVERIFIED until V2: with 5 mm fit noise and 22 scans the slope error is about 0.002 m/s, so about 5 % at 0.03 m/s and 2 % at 0.1 m/s. Static distance (mean of 5 scans at rest) about 3 mm.
- Forward runs move away from the wall. The return drive moves back toward the wall, where the lidar sees the travel direction.

### What stays manual

| Quantity | Automatic | Manual part |
|---|---|---|
| Spin rate, w_min, sustained spin duty | yes (gyro) | V1: two full turns per direction against a floor mark, sign and size. After each spin sweep the user confirms that both tracks turned |
| Straight speed, v_min, sustained straight duty | yes (lidar) | V2: 0.25 m and 0.50 m against a tape. Fallback if the wall fit is not valid: tape marks + phone video, as in the old F4 |
| Breakaway | yes (gyro and wall distance) | The user watches that both tracks turn |
| Straightness / alpha trim | yes (gyro yaw per metre) | none |
| PWM pitch | no | The user types "acceptable" or "not acceptable" per frequency; "not acceptable" rejects it |
| Web-driven 0.5 m and 90° (F4.9c) | `/odom` deltas by the tool | The user drives from the web UI and types the tape and floor-mark readings |
| Track overhang behind the lidar | no | Ruler, once, in P2 |

## Safety and abort rules

Clear space: the wall behind the robot; 2.5 m of free floor in front, closed at 2.5 m by a soft barrier (cushions or a cardboard box), because forward runs drive toward the sector the lidar cannot see; 0.5 m free on each side; no people or pets in the area; the floor type the robot will work on. Spin runs use a separate start pose with at least 0.8 m to every object; the user moves the robot there by hand. Charger unplugged, no cable on the robot. Pack ≥ 11.4 V at rest at the start of the session. Tracks on the floor, never on a table. Servos are not needed.

Network: the raw map is live on domain 42. If the LAN is shared with another ROS machine, run launch and tool with `ROS_LOCALHOST_ONLY=1` (the web page still works; it uses HTTP).

Stop paths, fastest first:

1. Ctrl-C in the tool terminal (also SIGTERM and SIGHUP): five zero Twists, each guarded on its own, then exit.
2. **Web stop pad:** a touch of the joystick, the D-pad or an arrow key in the web page of the calibration launch publishes a zero Twist (decision 14). The tool sees a `/cmd_vel` message it did not send, aborts and sends zero. A zero from the web alone would not be enough: the tool's next command 50 ms later would override it, so the abort is what stops the run. **The Space key is not a stop gesture.**
3. The tool's own abort rules (table below).
4. A closed SSH session: the tool gets SIGHUP (it does not run in tmux) and stops as in 1. This covers a closed session only. A silent Wi-Fi loss does not close the session (`ClientAliveInterval` is 0); it is bounded by stop path 5. Optional, the user's choice: set `ClientAliveInterval 5` and `ClientAliveCountMax 2` in the robot's sshd config (system configuration, not part of this plan).
5. The fixed end of the run. Every run is at most 90 s and needs its own typed `yes`.
6. The 1 s watchdog in `robot_controller`, if the tool dies or its loop stalls.
7. Ctrl-C of the launch: `stopOutputs()` in `robot_controller`. (The all-off handler is for a crash or `kill -9` of the node; it is not relied on at a launch shutdown.)
8. Lift the robot, main switch.

**After every zero the tool confirms rest** within 1.5 s: applied duty 0, \|yaw rate\| < 0.05 rad/s, wall distance stable within 0.01 m. If not, it runs `/usr/sbin/i2cset -y 7 0x60 0xfd 0x10` once (all outputs off), prints "ROBOT STILL MOVING: lift it, main switch" and exits with code 4.

Signal handling: `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)`; the tool installs its own SIGINT, SIGTERM and SIGHUP handlers after init. In the `finally` block the signals are set to ignore, each of the five zeros is published in its own `try`, and the log records how many zeros were **published**. A zero that could not be published gives exit code 5.

UNVERIFIED until the gate: that `pixi run` passes SIGHUP on to the Python process (step G2).

**With the normal bring-up (verification steps) the web joystick is a real drive command.** It still aborts the tool, but the robot then follows the joystick until it is released. For a stop there, release the stick.

Foreign-message rule (count based, with a warm-up): before the first command of a run the tool publishes zero Twists until the count it receives on its own `/cmd_vel` subscription has equalled the count it sent for 1 s without a break (time-out 3 s → abort, nothing was commanded). received − sent at that moment is the baseline. From then on any rise above the baseline means some other node published: abort. The values are not compared, so a foreign zero is seen as well. A new run is refused within 2 s of an abort (the web node's zero burst may still be arriving). Preflight refuses to start when `/cmd_vel` has more than 2 publishers (tool + web node).

Loop rule: one loop, 20 Hz. Each iteration: `poll` (50 ms) → evaluate the abort rules → publish exactly one Twist (the scheduled command, or zero after an abort). There is no separate publish timer. If the loop stalls, nothing is published and the watchdog stops the base after 1 s. If the abort evaluation itself raises, the command is zero.

| Abort rule | Limit |
|---|---|
| Foreign `/cmd_vel` message | received − sent rises above its warm-up baseline |
| Warm-up | no 1 s of stable echo within 3 s |
| Applied duty differs from commanded duty × alpha (raw map only) | > 1.5 LSB (0.006) for 0.3 s |
| Applied duty is zero while the command is not (calibrated map only; the duty is not compared there) | 0.5 s outside a planned stall |
| Direction inverted | sign of the measured rate ≠ sign of the command for 0.5 s (\|rate\| above the motion threshold) |
| Over-speed | straight speed > 0.6 m/s, or \|yaw rate\| > 4.0 rad/s for 0.1 s |
| `max_duty` reported by the node | > 0.8 without `--allow-max-duty` (refuse to start) |
| IMU stale | no sample for 0.2 s, or never received |
| Scan stale | no scan for 0.5 s, or never received |
| `/applied_duty` stale | no report for 0.5 s, or never received |
| Battery | 3 readings in a row < 11.0 V at zero duty, or 3 in a row < 10.5 V under load, or unknown (NaN or not present) for 5 s |
| Travel in one straight segment | > 1.5 m |
| Wall distance (straight) | < 0.30 m or > 2.3 m |
| Obstacle, reverse / return drive | any `/scan_raw` range within ± 60° of straight back below (track overhang from P2 + 0.20 m) |
| Obstacle, forward | any `/scan_raw` range < 0.30 m in the sectors 40–75° left and right of forward (wider if the gate shows that parts of ± 40° see the floor ahead). **The rest of the front is blind (arm). The barrier at 2.5 m and the user cover it** |
| Obstacle, spin | any `/scan` range < 0.25 m |
| Sector without a valid range | 5 scans in a row in a sector that a rule of this table needs |
| Translation during a spin (heading gated) | each time the gyro-integrated yaw is within ± 10° of the start heading (a multiple of 360°) and the wall fit is valid: rear-wall distance differs from its start value by > 0.15 m |
| Wall fit invalid (straight) | 5 scans in a row |
| Yaw away from the start heading (straight) | > 15° |
| Return drive: no progress | wall distance fell < 0.01 m in 1.5 s |
| Run time | > planned time + 1 s, and never > 90 s |

Gyro saturation is handled in "Spin (gyro)": it invalidates the step, and after 0.3 s it ends the run without an abort code.

Exit codes of the tool: 0 done (and PASS), 1 abort or FAIL, 2 no TTY, 3 motion module not installed, 4 still moving after zero, 5 a stop Twist could not be published.

## Unit `calib-math` (pure functions, two files)

Files: `src/jetank_ros_main/tools/base_calib.py`, `src/jetank_ros_main/tools/base_safety.py`, `src/jetank_ros_main/test/test_base_calib.py`, `src/jetank_ros_main/test/test_base_safety.py`. Standard library only. No `rclpy` import. `base_safety.py` imports `base_calib.py` by file path.

### Frozen log schema (in `base_calib.py`, constant `RECORD_KINDS`)

One JSON object per line. Every record has `t` (float, seconds, the tool's monotonic clock) and `k` (kind).

| `k` | Fields | Units |
|---|---|---|
| `params` | `node` (dict of the node's parameters), `mode`, `sub`, `argv`, `laser_yaw_deg`, `overhang` | as in the yaml; m |
| `cmd` | `lin`, `ang`, `duty`, `sent` | m/s or raw duty, rad/s, duty, count |
| `rx` | `received` | count |
| `duty` | `left`, `right`, `spin`, `kick` | duty, duty, 0/1, 0/1 |
| `imu` | `g` [x, y, z], `a` [x, y, z], `stamp` | rad/s, m/s², message stamp s |
| `scan` | `stamp`, `angle_min`, `angle_inc`, `rear` (ranges of the ± 60° rear sector), `mins` (dict of sector minima), `wall` (`distance`, `angle_deg`, `rms`, `n`, `ok`) | s, rad, rad, m, m, m / ° |
| `odom` | `x`, `y`, `yaw`, `vx`, `wz` | m, m, rad, m/s, rad/s |
| `batt` | `v`, `i`, `present` | V, A, bool |
| `step` | `i`, `phase` (`start`, `measure`, `zero`), `duty`, `lin`, `ang`, `t0`, `t1` | — |
| `note` | `key`, `value` (typed answers: pitch, both tracks, tape reading) | — |
| `abort` | `reason` | — |
| `result` | `name`, `value`, `status` (`PASS`, `FAIL`, `INFO`) | — |
| `exit` | `signal`, `zeros_published`, `rest_confirmed`, `code` | — |

### Frozen types

```python
@dataclass
class State:                 # what the loop hands to the safety rules each iteration
    t: float                 # run time, s
    mode: str                # 'straight' | 'spin' | 'reverse' | 'zero'
    raw_map: bool
    sent: int; received: int; baseline: int
    cmd_duty: float; cmd_lin: float; cmd_ang: float; alpha: tuple
    applied: tuple | None    # (left, right) -- written Optional[...] in 3.10 syntax
    t_imu: float | None; t_scan: float | None; t_duty: float | None; t_batt: float | None
    volts: float | None; batt_present: bool
    yaw: float; yaw_rate: float; yaw_valid: bool
    wall: Wall | None; wall_start: float | None; travel: float; speed: float | None
    mins: dict               # sector name -> metres or None
    planned_s: float

Wall = NamedTuple('Wall', distance=float, angle_deg=float, rms=float, n=int, ok=bool)
Fit = NamedTuple('Fit', k=float, intercept=float, r2=float, span=float, n=int, dropped=int, ok=bool)
```

### `base_calib.py` (numerics, frozen)

```python
GYRO_LIMIT = 4.2
MIN_DUTY_SPAN = 0.15
V_REF = 11.0                 # lowest pack voltage the floors and kicks are valid for

duty_grid(lo, hi)            # [round(i * 0.05, 2)] for integer i; no float accumulation
desat_cap(params, mode)      # the one copy of v_cap = max_lin * (max_duty - i) / (1 - i)
fit_line(points)             # [(duty, rate)] -> Fit
straight_params(points, max_duty)
spin_params(points_ccw, points_cw, max_linear_velocity, max_duty)   # pooled |rate|; reports the per-duty ccw/cw ratio
floors(d_sust_straight, d_sust_spin, straight, spin, v_rest)        # with the voltage margin
slow_rates(floors, v_min, w_min, track_width)       # v_slow, w_slow: never zero
verify_rates(slow, v_at_max_duty, max_angular_velocity)   # midway between slow and top
web_limits(result)           # -> (linear, angular, slider)
rate_margin_check(result)    # every verify, kickstart and web rate >= 1.05 x its floor -> list of problems
gate(v_min, w_min)
next_alpha(history)
trim_duty(breakaway, max_duty)
rest_calibration(gyro, accel)
yaw_rate(gyro, bias, up); integrate_yaw(samples, bias, up, t0, t1); saturated(samples)
wall_fit(ranges, angle_min, angle_increment, laser_yaw_deg=180.0, half_sector_deg=20.0, half_width=0.35)  # -> Wall
sector_min(ranges, angle_min, angle_increment, laser_yaw_deg, lo_deg, hi_deg)  # -> m or None
steady_rate(series, t0, t1, tail, angle_deg=0.0)    # -> {'rate', 'stderr', 'n', 'valid'}
spin_moved(samples, bias, up, t0, t1)               # |integrated yaw| >= 3 deg
stalled_rate_stats(steps)    # mean and std of the yaw rate over the stalled steps of a ramp
breakaway_duty(ramps)        # the larger of the ramps
pwm_choice(table)            # see the PWM rule
sustained(steps, line_points)    # descending steps -> {'duty', 'rate', 'points', 'reason'}
propose_yaml(result)         # 14 keys + comments (values, date, voltages, lowest valid voltage, web limits, slider note)
check_yaml(path, result)     # the yaml holds the 14 proposed values and odom_linear_scale 1.0 -> list of problems
check_complete(result)       # see hardware acceptance 3 -> list of problems
synth_session(truth, seed, gyro_noise=0.0024, range_noise=0.005)
analyse(records)             # log records -> result dict (the same code path as on the robot)
```

Formulas and rules:

- Straight line: v = k_v × (d − i_s), d = the commanded duty before alpha. `duty_intercept_straight` = i_s. `max_linear_velocity` = k_v × (1 − i_s). v_at_max_duty = k_v × (`max_duty` − i_s).
- Spin line: \|w\| = k_s × (d − i_spin), fitted on the pooled points of both directions. Per duty the ratio CCW ÷ CW must be 0.85–1.15. `duty_intercept_spin` = i_spin. w100 = k_s × (1 − i_spin). `track_width` = 2 × `max_linear_velocity` / w100. `max_angular_velocity` = k_s × (`max_duty` − i_spin), clamped to 4.0 rad/s with `clamped: true`.
- Self-check: 1 rad/s through the forward map gives duty i_spin + 1 / k_s.
- **A fit is `ok`** with ≥ 3 valid points, duty span ≥ 0.15 (compared with a 1e-9 tolerance), r² ≥ 0.97, every kept point within 15 % of its own rate from the line, and line(d_sust) ÷ measured rate at d_sust within 0.85–1.15. If the full set is not ok, `fit_line` drops the lowest-duty points one at a time, at most two, while the span stays ≥ 0.15. Probe points may join the fit. `--accept-low-confidence` can waive r², residual and consistency; **it cannot waive the span rule or the point count**.
- **Sustained step (sweep):** a step is sustained only if its rate is ≥ 70 % of the line through the higher steps. The first step below that is the stall; d_sust = the duty of the step above it. Straight: a step with \|yaw rate\| > 0.10 rad/s and a falling speed is "one track stalled": it completes the sweep, is left out of the fit, and is not an abort. The lowest three steps of every sweep are measured twice (a second segment); the higher d_sust of the two wins. For spin, the higher d_sust of the two directions wins.
- **Floors from duty, with the voltage margin.** d_floor = min(`max_duty`, d_sust × V_rest ÷ 11.0), V_rest = the rest voltage of that sweep (never below a factor of 1). `min_wheel_speed_straight` = max(0, k_v × (d_floor_straight − i_s)). `min_wheel_speed_spin` = max(0, k_s × (d_floor_spin − i_spin)) × `track_width` / 2. The breakaway duties get the same factor. The yaml comment and `result.json` state "valid down to 11.0 V at rest".
- Transcription check, in `fit` and `check_yaml`: the forward map at each floor gives a duty ≥ d_floor − 0.004 (1 LSB).
- v_min and w_min = the measured rates at d_sust. They go to the gate and the log, not into the floors.
- Slow rates (a floor can be 0): v_slow = max(`min_wheel_speed_straight`, v_min). w_slow = max(`min_wheel_speed_spin` × 2 / `track_width`, w_min).
- **Verify rates:** v_verify = 0.5 × (v_slow + v_at_max_duty). w_verify = 0.5 × (w_slow + `max_angular_velocity`). Kick-start rates: 1.05 × v_slow, 1.05 × w_slow.
- Web limits: linear = min(0.5, v_at_max_duty). angular = min(`max_angular_velocity`, max(1.0, 2.6 × w_slow)). slider = 0.5 when 0.5 × linear ≥ 1.3 × v_slow, else min(1.0, 1.3 × v_slow ÷ linear); the proposal prints "web speed slider at least NN %" when it is above 0.5.
- `rate_margin_check`: v_verify, w_verify, the kick-start rates and the web rates at the printed slider are each ≥ 1.05 × their floor. A problem blocks the proposal.
- Alpha search (`next_alpha`): round 1 at 1.0 / 1.0 gives rad per metre κ0. Done when \|κ\| ≤ 0.09 (10 cm over 1.5 m). Round 2 lowers the faster side by 0.05 (κ > 0, curving left: the right side). Round 3 takes the secant through the two results to κ = 0. Alpha stays within 0.80–1.00; at most 3 rounds. κ of a round = the mean of two trim runs, each 1.0 m long, each without its first 1 s.
- Trim duty = 0.5 × (breakaway + `max_duty`), at most `max_duty` − 0.05.
- **PWM rule (`pwm_choice`).** Breakaway is measured in the order 1526, 254, 100, 1526 Hz. Duties are compared as integer steps of 0.05. The two 1526 results must agree within one step, else the comparison is repeated (drift). A frequency is rejected when the mean yaw rate of its stalled spin steps is above 0.02 rad/s in size (false rate from PWM aliasing), or when the user's pitch note is "not acceptable". A lower frequency wins only if its spin breakaway is at least two steps (0.10) lower than at 1526 Hz in both ramps. Otherwise 1526 Hz stays.
- Gate: straight pass when v_min ≤ 0.15 m/s. Spin pass when w_min ≤ 1.0 rad/s; pass-with-shim for 1.0 < w_min ≤ 1.5; stop above 1.5.

### `base_safety.py` (rules and schedules; may change once after the gate)

```python
raw_twist(mode, duty, node_params)       # uses the node's track_width; straight (d, 0), spin (0, d / (track_width / 2))
ramp_schedule(mode, max_duty)            # breakaway: 0.15 .. max_duty on the duty grid, 1 s on / 1 s zero
probe_schedule(mode, breakaway, max_duty)    # breakaway + 0.05 upward, 1 s per step; the loop ends it early
sweep_schedule(mode, start_duty, max_duty, breakaway, step_s)
hold_schedule(mode, duty, seconds)       # stop drill
return_schedule(breakaway, max_duty, duty=None)   # reverse at breakaway + 0.10; --duty at most breakaway + 0.20; never above max_duty
return_plan(distance, measured_speed=None)   # run durations: distance / (measured_speed or 0.02), each <= 80 s
foreign_seen(sent, received, baseline)
warmup_done(history)                     # 1 s of received == sent
spin_translation(yaw, yaw_valid, wall, wall_start)   # metres or None
battery_reason(readings)                 # rest and loaded limits, unknown
abort_reason(state, limits)              # one clause per row of the abort table; str or None
next_command(t, schedule, state, limits) # (lin, ang, reason); zero for ever after a reason; zero if abort_reason raises
probe_end(state)                         # speed > 0.5 m/s or |yaw rate| > 3.5 rad/s -> True
rest_confirmed(samples)                  # duty 0, |yaw rate| < 0.05, wall stable within 0.01 m
```

Every schedule ends with a zero entry.

### Tests

`test_base_calib.py`, at least these 52 (importlib by path):
`fit_line_exact`, `fit_line_r2_with_noise`, `fit_not_ok_below_three_points`, `fit_not_ok_below_duty_span`, `fit_ok_at_span_boundary` (0.65–0.80 on the grid is ok), `fit_drops_at_most_two_low_points`, `fit_point_residual_15_percent_rule`, `fit_line_vs_vmin_consistency`, `straight_params_example` (points (0.4, 0.02), (0.6, 0.06), (0.8, 0.10) → i 0.3, k_v 0.2, max 0.14, v at 0.8 = 0.10), `spin_params_example` ((0.6, 0.5), (0.7, 1.0), (0.8, 1.5) both directions, max linear 0.14 → i 0.5, k_s 5, w100 2.5, track width 0.112, max angular 1.5), `spin_params_pooled_directions_and_ratio`, `spin_forward_map_selfcheck`, `max_angular_clamped_at_4`, `floors_from_sustained_duty`, `floors_voltage_margin` (V_rest 12.1 → factor 1.1, capped at `max_duty`), `floor_transcription_check`, `floors_zero_when_sustained_below_intercept`, `slow_rates_never_zero`, `verify_rates_above_floor` (d_sust 0.70, i 0.5, `max_duty` 0.8: w_verify ≥ 1.05 × the floor rate; the old 0.5 × max would not be), `web_limits_and_slider_note`, `rate_margin_check_flags_low_rate`, `gate_boundaries`, `next_alpha_secant_and_clamp`, `trim_duty_midpoint_and_clamp`, `rest_calibration_measured_values`, `rest_calibration_rejects_motion`, `yaw_rate_sign_minus_y_up`, `integrate_yaw_quarter_turn`, `saturated_flag`, `wall_fit_flat_wall`, `wall_fit_wall_turned_10_deg`, `wall_fit_across_array_wrap`, `wall_fit_lateral_window`, `wall_fit_rejects_few_points_and_nan`, `sector_min_ignores_nan_and_none_when_empty`, `steady_rate_slope_with_cos_correction`, `step_valid_half_window_rule`, `spin_moved_needs_3_degrees`, `aliased_vibration_is_not_breakaway` (a 100.06 Hz sine of 0.03 rad/s sampled at 100 Hz gives no breakaway), `aliased_frequency_rejected`, `breakaway_duty_two_ramps`, `pwm_choice_needs_two_steps_in_both_ramps`, `sustained_70_percent_rule`, `sustained_one_track_stall_straight`, `sustained_skips_saturated_step`, `sustained_repeat_worst_wins`, `duty_map_literal_vectors` (duty values copied as literals from `jetank_motor_control/test/test_duty_map.cpp` for `desat_cap` and the forward map), `desat_cap_matches_duty_map`, `record_schema_roundtrip` (every kind of `RECORD_KINDS` written and read with `json.loads`), `synth_session_seeded_and_noisy` (same seed → same records), `analyse_recovers_synthetic_truth` (sensor-level noise; every key within 5 %, keys whose truth is 0 within an absolute 0.005), `analyse_negative_controls` (a session with a 30 % wrong gyro scale, and one with a wall at 15°, do **not** reproduce the truth within 5 %).

`test_base_safety.py`, at least these 20:
`ramp_schedule_exact_grid`, `duty_grid_no_float_drift`, `probe_schedule_ascending_ends_with_zero`, `sweep_segment_starts_moving_above_breakaway`, `hold_and_return_schedules_end_with_zero`, `return_duty_fixed_and_capped`, `raw_twist_from_node_params`, `foreign_seen_counts`, `foreign_trailing_zeros_after_abort` (the web zero burst after an abort is still foreign for a run started too early), `warmup_needs_one_second_stable`, `spin_translation_pure_rotation_no_abort`, `spin_translation_drift_aborts_at_start_heading`, `abort_reason_each_rule` (parametrized: per row one case just inside and one just outside the limit), `abort_reason_bad_inputs` (NaN battery, battery not present, a stream never received, a sector with no valid range, an empty `State`), `direction_inverted_aborts`, `over_speed_aborts`, `battery_rest_and_loaded_limits`, `next_command_zero_after_abort`, `next_command_zero_when_abort_reason_raises`, `return_no_progress_aborts`, `rest_confirmed_and_not_stopped`.

## Unit `check-odom` (what is left of F2.4)

Files: `src/jetank_ros_main/tools/robot_check.py`, `src/jetank_ros_main/test/test_robot_check_helpers.py`. `robot_check_ros.py` is not changed (`pubtest` already returns `applied`).

1. `MOTOR_DEFAULTS` and `load_motor_params(path=None)` also return `odom_linear_scale` (default 1.0), `duty_intercept_straight` (default 0.0) and `use_imu_yaw` (default true). `use_imu_yaw` is a Python `bool` on every path, also in the fallback that parses the file without the yaml module.
2. `expected_odom(lin, ang, seconds, params)` returns a band: lower = half, upper = 1.5 × of (clamped and desaturated command × seconds × `odom_linear_scale`); the desaturation cap is `max_linear_velocity × (max_duty − i) / (1 − i)` (`duty_map.hpp:170`). The yaw part keeps its lower bound and gets the same upper bound. Row 5a.5 for forward / backward fails outside the band.
3. New pure helper `spin_applied_ok(samples, ang)`: true when at least half of the kick-free samples have left and right duty of opposite sign, with the right duty sign equal to the sign of `ang`.
4. Row 5a.5 for turns (`:865-870`): when `use_imu_yaw` is true, PASS on `spin_applied_ok` and print the odom yaw as value with the note "tracks off the ground: gyro yaw stays near 0". When false, keep today's yaw test (with the upper bound).
5. Tests: the three new keys from a file, from defaults and from the no-yaml path (`use_imu_yaw` is `bool` each time); `expected_odom` with scale 0.11 and today's values gives a lower bound of 0.033 m; with `max_linear_velocity` 0.14, intercept 0.3, `max_duty` 0.8 and command 0.4 gives 0.075 m; the upper bound is three times the lower; `spin_applied_ok` true for a left spin, false for a wrong direction, false for same-sign duties, false for an empty list. The existing 8 tests still pass (adapted to the band where needed).

Everything else of the long F2.4 row (5a.3 polling, zero-command case, `estop` case, negative controls, "current drawn" as FAIL) stays in `robustness-followup-plan.md` section 5.

## Unit `calib-launch`

Files: `src/jetank_ros_main/launch/base_calibration.launch.py`, `src/jetank_ros_main/test/test_base_calibration_launch.py`. Started by path, so no build is needed.

- Arguments: `pwm_frequency` (default `1526`), `max_duty` (default `0.8`), `raw` (default `true`), `left_alpha` and `right_alpha` (default `1.0`), `web` (default `true`), `lidar` (default `true`).
- Frozen helpers in the file (pure, tested by import):
  - `controller_overrides(pwm_frequency, max_duty, raw, left_alpha, right_alpha) -> dict`. It takes the argument strings and converts them: `pwm_frequency` and `breakaway_ms` to `int`, everything else to `float`. A `pwm_frequency` that is not an integer string raises `ValueError`. Always: `pwm_frequency`, `max_duty`, `left_motor_alpha`, `right_motor_alpha`. When `raw` is true also: `duty_intercept_straight: 0.0`, `duty_intercept_spin: 0.0`, `max_linear_velocity: 1.0`, `track_width: 0.11`, `max_angular_velocity: 20.0`, `min_wheel_speed_straight: 0.0`, `min_wheel_speed_spin: 0.0`, `breakaway_duty_straight: 0.0`, `breakaway_duty_spin: 0.0`, `breakaway_ms: 0`, `odom_linear_scale: 1.0`.
  - `web_arguments() -> dict`: `{'max_linear': '0.0', 'max_angular': '0.0'}` (stop pad).
  - `build_actions(context_values) -> list`: the launch actions for a dict of argument values. `generate_launch_description` only declares the arguments and calls it through an `OpaqueFunction`.
- `robot_controller` from `jetank_motor_control`, name `robot_controller`, parameters = [installed `motor_params.yaml`, override dict] in that order (the overrides are last, so they win). `respawn=False`. **No `on_exit=Shutdown` on the node.**
- All-off: an `OnProcessExit` handler on `robot_controller` runs `/usr/sbin/i2cset -y 7 0x60 0xfd 0x10` and logs "all-off written" or "all-off FAILED". A second `OnProcessExit`, on that all-off action, emits `Shutdown` (a dead driver ends the session, after the outputs are off).
- Include `jetank_navigation/launch/imu.launch.py`; `lidar.launch.py` when `lidar` is true; `jetank_web_control/launch/web_control.launch.py` with `web_arguments()` when `web` is true.
- A `LogInfo` line: "CALIBRATION launch: raw duty map, odometry is NOT valid, do not run SLAM or Nav2".
- Tests (import by path; nothing is started), 10: `overrides_int_types`, `overrides_float_types`, `string_arguments_are_converted`, `invalid_pwm_raises`, `raw_false_keeps_yaml_map`, `overrides_are_the_last_parameter_source`, `respawn_is_false_and_no_shutdown_on_node`, `alloff_handler_uses_absolute_path`, `web_arguments_zero_limits`, `generate_launch_description_builds`.
- UNVERIFIED until the gate: that the web node starts without camera and MoveIt, and that it accepts 0.0 limits and then publishes zeros. Fallback: `web:=false`; stop path 2 is then a second terminal with `ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{}"`.

## Unit `web-limits` (U9)

File: `src/jetank_ros_main/launch/unified.launch.py`.

Two new arguments `web_max_linear` (default `0.5`) and `web_max_angular` (default `1.0`), passed to `web_control.launch.py` as `max_linear` / `max_angular` (`:294-297`). Nothing else changes; the defaults are today's values, so the sim is unchanged. No test file; the acceptance is the `--show-args` check.

`robot_hw.launch.py` is edited later, in F4.8, by the hardware unit: it declares the same two arguments with the calibrated values as defaults and forwards them to `unified`. Until then it does not pass them and today's 0.5 / 1.0 apply.

## Unit `calib-static` (needs `calib-math`): the loop and the tool without motion

Files: `src/jetank_ros_main/tools/base_loop.py`, `src/jetank_ros_main/test/test_base_loop.py`, `src/jetank_ros_main/tools/base_staircase.py`, `src/jetank_ros_main/test/test_base_staircase.py`.

### `base_loop.py` (frozen; the motion unit must not edit it)

```python
class Io(Protocol):
    def poll(self, timeout: float) -> State: ...     # drains everything queued, returns a snapshot
    def publish(self, lin: float, ang: float) -> None: ...
    def now(self) -> float: ...
    def all_off(self) -> bool: ...                   # /usr/sbin/i2cset, once

class RosIo:                 # the only rclpy user; topic names injectable (cmd_vel_topic=...)
run_schedule(io, schedule, limits, log) -> int       # exit code
```

- `RosIo`: `rclpy.init(signal_handler_options=SignalHandlerOptions.NO)`. Publishes `/cmd_vel` (depth 10). Subscribes `/cmd_vel`, `/robot_controller/applied_duty`, `/imu/data_raw` (sensor QoS), `/scan_raw` and `/scan` (sensor QoS), `/battery_state`, `/odom`. Callbacks only append to deques. `poll(timeout)` spins with `spin_once(timeout_sec=0)` in a loop until its deadline, then turns the deques into one `State` snapshot and writes the log records. Reads the node parameters once through `/robot_controller/get_parameters`.
- `run_schedule`: warm-up (decision in "Safety"), then per iteration `io.poll(0.05)` → `base_safety.next_command(...)` → exactly one `io.publish(...)`. No timer. Signal handlers for SIGINT, SIGTERM and SIGHUP are installed here, after init, and only set a flag. `finally`: signals ignored; five zeros, each in its own `try`; the count of published zeros goes to the `exit` record; rest confirmation; `all_off` and exit code 4 if not at rest; exit code 5 if a zero failed.
- Tests in `test_base_loop.py` (fake `Io`, fake clock), 12: `warmup_waits_for_stable_echo_then_baseline`, `warmup_timeout_aborts_before_any_command`, `loop_publishes_exactly_once_per_iteration`, `loop_publishes_zero_after_abort_and_never_a_command_again`, `loop_stall_publishes_nothing`, `poll_drains_n_queued_messages`, `zero_on_exception_and_on_signal`, `zero_publish_raising_still_attempts_remaining_and_exits_nonzero`, `second_signal_during_zeroing_does_not_abort_zeros`, `not_stopped_after_zero_escalates` (all-off called once, exit 4), `refuses_new_run_within_2s_of_abort`, and one real-rclpy test `real_signals_publish_five_zeros`: a subprocess runs `run_schedule` with a zero schedule on `ROS_DOMAIN_ID=77`, `ROS_LOCALHOST_ONLY=1` and the injected topic `/f4_selftest_cmd_vel`; the test sends SIGINT, SIGTERM and SIGHUP in turn and a listener counts 5 zeros each time. This test touches no robot topic and no hardware.

### `base_staircase.py` (the command line)

`rclpy` is imported only inside `RosIo`. `--help`, `selftest` and `fit` run with `rclpy` blocked from import. Motion sub-commands are registered in the argument parser here and call `base_motion.run(args)`. Order of checks for a motion sub-command: (1) no TTY → exit 2 with the word "TTY"; (2) `base_motion.py` missing → exit 3; (3) typed `yes`, else nothing is published.

| Sub-command | Motion | Does |
|---|---|---|
| `preflight [--mode straight\|spin]` | no | Topics alive and their rates, pack voltage, node parameters (raw or calibrated map, `max_duty`, alphas, `track_width`, PWM frequency and the prescale it implies), `/cmd_vel` publisher count ≤ 2, `/usr/sbin/i2cset` resolvable, rest calibration. `straight`: wall fit, angle, distance 0.35–0.50 m, clear sectors. `spin`: every `/scan` range > 0.60 m. Typed questions: "Robot on the floor, not on a table?", "Arm and camera tilt strapped?", "Charger unplugged, no cable on the robot?", "Barrier at 2.5 m, no people or pets?". PASS / FAIL per line; exit 1 on a FAIL |
| `preflight --stop-test [--wait S]` | no (zero Twists only) | Calls `run_schedule` with a zero schedule for S seconds (default 20): the same warm-up, loop, signal handling and exit path as a motion run. Reports a foreign `/cmd_vel` message and whether it was a zero |
| `measure --gyro` | no (user turns the robot) | Integrates the gyro until the robot is still for 2 s; asks for the true angle; writes a PASS / FAIL `result` record |
| `measure --wall` | no (user pushes the robot) | Wall distance at rest before and after; asks for the tape reading; PASS / FAIL record |
| `measure --odom` | no (user drives from the web UI) | `/odom` distance and yaw change between two Enter presses; asks for the tape or floor-mark reading and the direction; PASS / FAIL record (F4.9c) |
| `fit [session...]` | no | Analyses recorded sessions again from their JSONL logs (this is also the replay), prints the table, runs `rate_margin_check` and the transcription check, writes `result.json` and `proposed_motor_params.yaml`. A fit that is not `ok` blocks the proposal unless `--accept-low-confidence <key>` names it (never for the span rule) |
| `fit --check-yaml` | no | `check_yaml` on the live `motor_params.yaml`: exit 0 when it holds the 14 proposed values and `odom_linear_scale: 1.0` |
| `fit --check-complete` | no | `check_complete`: exit 0 when `result.json` holds every key of hardware acceptance 3, at least 3 PASS records per direction for F4.9a, F4.9b and F4.9c, and no FAIL record |
| `selftest` | no | `analyse(synth_session(...))` for a fixed truth and seed; exit 0 when every key is within tolerance |

Common options: `--laser-yaw-deg` (180), `--out` (default `~/jetank_checks/f4/<date-time>/`; a directory that exists and is not empty is refused).

Tests in `test_base_staircase.py` (no ROS), 13: `help_runs_with_rclpy_blocked`, `selftest_exit_zero_with_rclpy_blocked`, `fit_reanalyses_synthetic_session`, `fit_writes_proposal_with_14_keys_and_web_note`, `fit_check_complete_requires_three_pass_per_direction`, `fit_check_yaml_detects_wrong_key_and_scale`, `low_confidence_blocks_proposal_without_flag`, `span_rule_not_overridable`, `motion_subcommand_tty_check_first_exit_2`, `motion_subcommand_not_installed_exit_3`, `out_dir_must_be_empty`, `measure_writes_pass_fail_record_and_exit_code`, `stop_test_calls_run_schedule`.

## Unit `calib-motion` (after the hardware gate): schedules and motion sub-commands

Files: `src/jetank_ros_main/tools/base_motion.py`, `src/jetank_ros_main/test/test_base_motion.py`. It imports `run_schedule` and `RosIo` from `base_loop.py` and does not edit that file.

Raw-map runs refuse to start unless the node reports the raw map; calibrated runs refuse to start when it does. Every run: typed `yes`, at most 90 s. `verify` writes PASS / FAIL `result` records and exits 1 on a FAIL.

| Sub-command | Map | Does |
|---|---|---|
| `hold --mode straight\|spin --duty D --seconds S` | raw | Constant duty for S seconds (at most 20). Used for the stop drill |
| `breakaway --mode straight\|spin` | raw | From rest: 0.15 to `max_duty` on the duty grid; each step 1.0 s on, 1.0 s zero. Stops at the first step that moves. Two ramps; result = the larger duty. Spin does both directions. Moved: spin = \|integrated yaw\| ≥ 3°; straight = wall distance change > 0.02 m. A straight step with \|integrated yaw\| ≥ 3° and less than 0.02 m is "one track only" and does not count. Logs the mean and std of the yaw rate over the stalled steps. Asks for the pitch note |
| `probe --mode straight\|spin` | raw | Ascending: breakaway + 0.05 upward on the grid, 1 s per step, to `max_duty`. Ends early, with a zero, at speed > 0.5 m/s or \|yaw rate\| > 3.5 rad/s. Prints the `--start-duty` for the sweep (the last duty below those limits). Its valid points may join the fit |
| `trim` | raw | One straight run of 1.0 m at the trim duty; rad per metre without the first 1 s. Two runs per round; `next_alpha` on their mean |
| `sweep --mode straight\|spin [--start-duty D] [--direction ccw\|cw]` | raw | One segment per run. Start phase: 1 s at min(`max_duty`, max(breakaway + 0.05, D)), not measured. Then D (default: the probe's value), then down 0.05 per step. Step 3 s straight, 2 s spin. The segment ends, with a zero, at the first of: the stall (see "Sustained step"); the next step would pass 1.5 m of travel or 2.3 m wall distance; the next step would pass 80 s. The tool prints the next `--start-duty`, or "sweep complete", or "repeat the lowest part: --start-duty X" (once per sweep). After a completed spin sweep it asks "Both tracks turned down to duty X? (yes/no)"; "no" marks the sweep invalid. With `--allow-max-duty 0.9` only steps above 0.8 are run, and only after 60 s of rest |
| `return [--duty D]` | raw | Reverse at breakaway + 0.10 (D at most breakaway + 0.20, never above `max_duty`) until the wall distance is back at the start value + 0.02 m. Fixed duty, no escalation; no progress is an abort. Planned time from `return_plan`; a long return is two runs. Logs the return speed and compares it with the straight line as a cross-check. Checks the wall angle at the end |
| `kickstart --mode straight\|spin` | calibrated | 10 starts from rest at 1.05 × v_slow or w_slow, 2 s each, 1.5 s rest. Reports per start the mean rate between 1.0 and 2.0 s and the applied duty |
| `verify --distance 0.5` | calibrated | Commands v for the time that gives 0.5 m. Nominal: 3 forward and 3 back at v_verify. Slow: 1 each at 1.1 × v_slow, **reported only, not graded**, split so that no run passes 90 s. Compares the real change (lidar) with the `/odom` change |
| `verify --angle 90` | calibrated | Nominal: 3 left and 3 right at w_verify. Slow: 1 each at 1.1 × w_slow, reported only. Compares the gyro angle with the commanded angle, signed |

Every step logs the pack voltage at rest before the run, the lowest voltage under load and the peak `BatteryState.current`.

Tests in `test_base_motion.py` (fake `Io`, fake clock, no ROS), 13: `uses_run_schedule_of_base_loop` (same function object), `declined_yes_publishes_nothing`, `one_yes_per_run`, `raw_run_refuses_calibrated_map_and_reverse`, `calibrated_run_skips_duty_match`, `probe_ends_at_speed_limit_and_prints_start_duty`, `sweep_segment_ends_at_travel_limit_and_prints_next_start_duty`, `spin_sweep_asks_both_tracks_and_no_invalidates`, `kickstart_uses_slow_rate_when_floor_is_zero`, `verify_grades_median_of_forward_nominal_runs_only`, `verify_writes_pass_fail_and_exit_code`, `return_fixed_duty_no_escalation`, `gate_fixture_logs_analyse` (the real logs recorded in visit 1, committed under `test/fixtures/f4`, load and analyse without error).

## Hardware procedure

All commands from `/home/koen/workspaces/ros2_ws`. The launch runs in tmux (`tmux new -s f4`). **The tool runs in a plain SSH shell, not in tmux.** `T` stands for `ROS_DOMAIN_ID=42 ~/.pixi/bin/pixi run python src/jetank_ros_main/tools/base_staircase.py`. `L` stands for `ROS_DOMAIN_ID=42 ~/.pixi/bin/pixi run ros2 launch src/jetank_ros_main/launch/base_calibration.launch.py`. Every motion command asks for a typed `yes`.

### Visit 1: no-motion gate (unit `hw-gate`, before `calib-motion` is written)

The tracks are never commanded in this visit (zero Twists only).

| Step | Command / action | Pass |
|---|---|---|
| P1 | `~/.pixi/bin/pixi run bringup-stop`; check the prerequisite grep | "bring-up stopped" or "not running"; grep ≥ 1 |
| P2 | Robot on the floor. Fold the arm; strap the arm and the camera tilt. Charger unplugged. Rear 0.40 m from the wall, rear facing the wall. Barrier at 2.5 m in front. Measure with a ruler how far the tracks reach behind the lidar axis | by eye; the overhang in metres, typed into `preflight` |
| P3 | tmux: `L pwm_frequency:=1526` | log shows the CALIBRATION line, the PWM prescale line, IMU calibrated, no parameter type error, web node up without the camera |
| P4 | `T preflight --mode straight` | every line PASS: pack ≥ 11.4 V, IMU 100 Hz ± 10, scan ≥ 8 Hz, raw map active, `max_duty` ≤ 0.8, ≤ 2 `/cmd_vel` publishers, `i2cset` resolvable, wall fit valid with \|angle\| ≤ 10° and distance 0.35–0.50 m, sectors clear |
| G1 | Open `http://192.168.1.16:8080`. `T preflight --stop-test`, then touch the joystick; again with the D-pad; again with an arrow key | foreign message seen each time, and it is a zero. The tracks do not move |
| G2 | `T preflight --stop-test --wait 60`, then close the SSH session. Log in again and read the newest log | the tool is gone (`pgrep -f base_staircase` prints nothing) and the `exit` record shows SIGHUP and 5 zeros published. If not: the motion brief adds its own forwarding (for example `exec`), and G2 is repeated in visit 2 before any motion |
| G2b | `T preflight --stop-test --wait 60`, then Ctrl-C | `exit` record: SIGINT, 5 zeros published, exit code 1 |
| G3 | Stale-sensor drill, during `T preflight --stop-test --wait 60`: `kill -STOP $(pgrep -f rplidar_node)`, wait, `kill -CONT …`; the same with `icm20948_node` in a second run | abort "scan stale" within 0.6 s, and "IMU stale" within 0.3 s, in the log |
| G4 | All-off drill, outputs at zero: `kill -9 $(pgrep -x robot_controller)` | launch log shows "all-off written" and no "NOT forced off" / "FAILED"; `/usr/sbin/i2cget -y 7 0x60 0xfd` has bit 4 set (0x10); the launch ends. Relaunch for the next steps |
| G5 | Record 5 s of `/scan_raw` (`T preflight` writes it): which beams inside ± 40° of forward see the arm, and which see the floor ahead | written in the log; beams in −40..−15° and +27..+40° that see beyond 0.5 m are added to the forward obstacle rule in the motion brief |
| V1 | `T measure --gyro`: turn the robot by hand **two** full turns counter-clockwise against a floor mark; repeat clockwise | counter-clockwise reads **+**684 to **+**756°; clockwise −684 to −756°. Wrong sign or size: stop, this must be solved first |
| V2 | `T measure --wall`: push the robot 0.25 m forward along a tape, then a second measurement over 0.50 m | +0.235 to +0.265 m and +0.47 to +0.53 m (away from the wall is positive). Outside: use the tape + video fallback for all straight steps and say so in the log |

The logs of G1–G5, V1 and V2 are copied to `src/jetank_ros_main/test/fixtures/f4/` and committed (test fixtures for the motion unit). Any FAIL here changes the motion brief, or reopens `base_safety.py`, before the motion unit starts.

### Visit 2: calibration (unit `hw-calibration`)

P1–P4 again first. Spin steps: move the robot by hand to the spin pose and run `T preflight --mode spin`.

| Step | Command | Measured | Pass | Keys |
|---|---|---|---|---|
| F4.1 | `T breakaway --mode straight`, `T return` | first duty that moves the robot ≥ 0.02 m with both tracks; larger of two ramps | a duty ≤ `max_duty` − 0.10 is found | `breakaway_duty_straight` |
| Stop drill | `T hold --mode straight --duty <breakaway + 0.05> --seconds 15`, three times: stop it by a web touch, by Ctrl-C, and by `kill -9` of the tool from a second shell. `T return` after each | time to standstill; the watchdog line in the launch log for the third | all three stop the robot; the third within 1.2 s by eye and with the watchdog line. A failure ends the visit |
| F4.2 | `T breakaway --mode spin` | first duty with \|integrated yaw\| ≥ 3°, both directions; stalled-step yaw-rate mean and std; pitch note | a duty ≤ `max_duty` is found | `breakaway_duty_spin` |
| F4.1 / F4.2 at other PWM frequencies | order 1526 (done), 254, 100, 1526 again: Ctrl-C the launch, `L pwm_frequency:=…`, `T preflight`, both breakaway commands | as above per frequency | `pwm_choice` (PWM rule); one frequency chosen; relaunch with it for all later steps | `pwm_frequency` |
| F4.5 | `T trim`, `T return`, `T trim`, `T return` (one round); if not done: relaunch with the printed `left_alpha:=… right_alpha:=…`, next round. At most 3 rounds | rad per metre, mean of the two runs | \|rad per metre\| ≤ 0.09. Not reached after 3 rounds: keep the best alphas and record the value (it moves the F4.9a line, see there) | `left_motor_alpha`, `right_motor_alpha` |
| Probe | `T probe --mode straight`, `T return`; in the spin pose `T probe --mode spin` | speed per duty going up; the sweep start duty | no over-speed abort; a start duty is printed | — |
| F4.3 + F4.4 | `T sweep --mode straight --start-duty <probe>`, `T return`, further segments as printed, then the repeat of the lowest part | speed per duty down to the stall; d_sust; v_min; rest and loaded voltage, current | fit `ok`; rest voltage of all segments within 0.3 V | `duty_intercept_straight`, `max_linear_velocity`, `min_wheel_speed_straight` |
| F4.6 + F4.7 | spin pose; `T sweep --mode spin --direction ccw --start-duty <probe>`, then `cw`; further segments and the repeat as printed; answer the "both tracks" question | yaw rate per duty, both directions; d_sust; w_min | fit `ok`; CCW ÷ CW per duty 0.85–1.15; both "both tracks" answers yes; rest voltage within 0.3 V of the straight sweep | `duty_intercept_spin`, `track_width`, `max_angular_velocity`, `min_wheel_speed_spin` |
| Decision point N2 | only if a sweep has a sustained duty span < 0.15 | — | The user decides: relaunch with `max_duty:=0.9` and run the upper steps with `--allow-max-duty 0.9` after 60 s rest, or stop and go to the gate's D19 list. No fit with a narrower span is used | `max_duty` (only if the user also wants 0.9 in normal use) |
| Fit | `T fit` | the table; transcription check; `rate_margin_check`; web limits and slider note | every fit `ok` and no margin problem. A fit that is not `ok` after one repeat of its sweep is shown to the user; it reaches F4.8 only with the user's explicit `--accept-low-confidence`, marked in the log. The span rule cannot be waived | file `proposed_motor_params.yaml` |

### F4.8 Write the values

1. Edit `src/jetank_motor_control/config/motor_params.yaml` with the 14 proposed keys: `duty_intercept_straight`, `duty_intercept_spin`, `max_linear_velocity`, `track_width`, `max_angular_velocity`, `min_wheel_speed_straight`, `min_wheel_speed_spin`, `breakaway_duty_straight`, `breakaway_duty_spin`, `breakaway_ms: 150`, `pwm_frequency`, `max_duty`, `left_motor_alpha`, `right_motor_alpha`. **In the same edit set `odom_linear_scale: 1.0`** and replace its comment (otherwise distance is scaled twice). The comments state "valid down to 11.0 V at rest".
2. `T fit --check-yaml` → exit 0.
3. Edit `src/jetank_ros_main/launch/robot_hw.launch.py`: declare `web_max_linear` and `web_max_angular` with the two values printed by `fit` as defaults, and forward them to `unified`. `~/.pixi/bin/pixi run -q ros2 launch jetank_ros_main robot_hw.launch.py --show-args` lists both with the new defaults.
4. If F4.5 ended above 0.09 rad per metre: write the F4.9a straightness line (recorded value + 0.03) into `result.json` now, before any verify run (`T fit` does this).
5. Ctrl-C the calibration launch and start the normal stack: `~/.pixi/bin/pixi run bringup -- mock`. The arm stays strapped. From here the web joystick drives the robot again.

### Verification with the calibrated map (still visit 2)

| Step | Command | Measured | Pass |
|---|---|---|---|
| F4.8k | `T kickstart --mode straight`, `T kickstart --mode spin` | rate 1–2 s after each start from rest at 1.05 × v_slow or w_slow; the applied duty | 10 of 10 starts reach ≥ 0.5 × v_slow or w_slow, and the applied duty after the kick is ≥ d_sust (independent of the fit). If not: set `breakaway_ms` to 250, then 400, restart and repeat; if it still fails, raise that floor to the lowest speed that starts 10 of 10 and record it |
| F4.9a | `T verify --distance 0.5` | real distance (lidar), `/odom` distance, yaw per metre | every nominal run (3 forward, 3 back): `/odom` ÷ real within 0.8–1.2, so a real 0.5 m reads 0.4–0.6 m. Straightness: the median \|yaw per metre\| of the **3 forward nominal runs** ≤ 0.09 rad/m (or the line written in F4.8 step 4). Reverse and slow runs are recorded, not graded for straightness |
| F4.9b | `T verify --angle 90` | gyro angle, commanded angle | every nominal run: +72 to +108° for a commanded +90°, −72 to −108° for −90° |
| F4.9c | `T measure --odom` while the user drives from the web UI, slider at the printed setting (default 50 %): 0.5 m along a tape (3 forward, 3 back) and 90° on a floor mark (3 left, 3 right) | tape and floor mark against the `/odom` change | every run: `/odom` reads 0.4–0.6 m for a taped 0.5 m, and ±72–108° with the right sign for a marked 90°. The robot drives forward and turns in place at that slider setting |
| Check | `~/.pixi/bin/pixi run bringup-stop`; tracks **off the ground**; `~/.pixi/bin/pixi run check --motion` (decline the arm prompts) | checker rows | 5a.2 driver outputs, 5a.3 and 5a.5 PASS for all four directions |
| Log | `T fit --check-complete` | keys and PASS records of acceptance 3 | exit 0 |

If F4.9a fails on straightness only: one more trim round (alpha in the yaml, restart, repeat F4.9a). At most one such round here.

### Go / no-go gate

- Straight: v_min ≤ 0.15 m/s → pass.
- Spin: w_min ≤ 1.0 rad/s → pass. 1.0–1.5 → pass for F7 / F8 only with the rotation shim, yaw tolerance ≥ 0.4 rad and pulse-and-pause turns. Above 1.5 → stop.
- Also record v_at_max_duty. If it is below 0.15 m/s the Nav2 speed limits of F8 must come down; that is F8 work.
- On a stop: the D19 order in `robustness-followup-plan.md:269` applies.

## Acceptance

Code (no motion): every command in the Execution Shape passes, including the per-unit test-name counts and the two lint tests; `/usr/bin/python3 src/jetank_ros_main/tools/base_staircase.py selftest` exits 0.

Hardware gate (visit 1): P1–P4, G1, G2, G2b, G3, G4, G5, V1, V2 pass or their fallback is recorded.

Hardware calibration (visit 2):

1. With `odom_linear_scale: 1.0` and the calibrated values: F4.8k, F4.9a, F4.9b and F4.9c pass (0.5 m reads 0.4–0.6 m; 90° reads ±72–108°; n = 3 per direction, tool-driven and web-driven).
2. `pixi run check --motion`: base rows PASS.
3. `T fit --check-complete` exits 0. It requires in `result.json`: both breakaway duties; the PWM table (four measurements, stalled-step yaw-rate statistics, pitch notes) and the chosen frequency; k_v, k_s, both intercepts; both sustained duties and floor duties with the voltage factor; v_min, w_min, v_at_max_duty; the CCW ÷ CW ratios; alphas and the last rad per metre; the stop-drill result; the kick-start result and the final `breakaway_ms`; the web limits and slider setting; rest voltage, lowest loaded voltage and peak current per step; the floor type; the gate answer; any low-confidence mark; at least 3 PASS records per direction for F4.9a, F4.9b and F4.9c; no FAIL record.
4. `T fit --check-yaml` exits 0, and the 14 keys and `odom_linear_scale: 1.0` are one commit in jetank_motor_control.

## Rollback

- Values: `git -C src/jetank_motor_control checkout <commit before F4.8> -- config/motor_params.yaml` **and** `git -C src/jetank_ros_main checkout <commit before F4.8> -- launch/robot_hw.launch.py` (web limits back to 0.5 / 1.0), then restart the bring-up. This also restores `odom_linear_scale: 0.11`. Never revert the speeds without the scale, or the scale without the speeds.
- Code: `git revert` the unit commits in jetank_ros_main. `check-odom` and `web-limits` can each be reverted alone.
- During the session: Ctrl-C the calibration launch; `pixi run bringup` loads the unchanged yaml.

## Known limitations

- One intercept and one speed line for both directions. Reverse is measured only in the return drives (cross-check) and in F4.9a.
- Speed depends on pack voltage. Floors and kicks carry a margin down to 11.0 V at rest; the speed scale itself is not compensated.
- Values hold for the floor type used.
- Most of the front is blind to the lidar. Forward safety is the barrier, the travel limit and the user.
- The gyro saturates at 4.36 rad/s. Faster spins cannot be measured, and `/odom` yaw under-reads them. `max_angular_velocity` is capped at 4.0.
- The IMU is on the arm chain; the arm must stay strapped during F4.
- Lidar speed accuracy is computed, not measured, until V2.
- Alpha multiplies the duty, so the trim is exact at one duty only. It also lowers the mean speed and changes the spin of the trimmed side; the sweeps run after the trim so the fitted lines contain this. A trim changed after the sweeps (the one extra round in F4.9a) is checked only by F4.9a and F4.9b.
- The foreign-message rule misses a foreign message only if one of the tool's own messages is lost at the same moment (reliable QoS on one host).
- Translation during a spin is judged only once per full turn, at the start heading, and not at all after a long saturation.
- A silent Wi-Fi loss does not stop a run before its end (at most 90 s) unless sshd keep-alives are set; the web stop pad needs the same Wi-Fi. The abort rules and the watchdog do not need the link.
- If the Jetson's kernel freezes, the PCA9685 holds the last duty. No software path covers that: lift the robot, main switch. Optional user step (sudo): install `tools/pca9685-alloff.service` so the outputs are off after a reboot.
- The web UI has no base Stop button. In the calibration launch the page is a stop pad (joystick, D-pad, arrow keys; not Space); in the normal bring-up it is a joystick. Opening or reconnecting the page sends one zero and so ends a running tool run.
- Slow verify runs are reported, not graded.

## What stays in the follow-up plan

- **F4.9 arcs, F4.10 stop overshoot and F4.11 pulse quantum** (user decision U8): no tool code and no visit for them here. F7.2, F8 and F11 need them; they are measured when those phases start, by hand or with a small addition to `base_motion.py`.
- The rest of F2.4 (5a.3 polling, zero-command and `estop` cases, negative controls, "current drawn" as FAIL).
- The D19 options when the gate says stop (longer kick, pulsed drive).
- Use of the numbers: `nav2_params_hw.yaml` (F8), mapping speed (F7.2), approach limits (F11.2), `hw_teleop.launch.py` (F5.6a; it takes over the web limits from `robot_hw.launch.py` when it is written).
- E-stop latch at the motor driver (F5.6b), IMU on the arm chain (section 9).
- The sim `wheel_separation` 0.14 m is **not** changed by this plan (cross-07).
- Vault: `05-Wiki/synthesis/jetank/jetank-dc-drive-chain.md` is stale after F4 and is refreshed with the measured values (user or the second-brain workflow).

## Execution Shape

```yaml
execution_shape:
  units:
    - id: calib-math
      covers: [F4-fit, F4-measure, F4-safety-rules]
      repo: src/jetank_ros_main
      depends_on: []
      owns_files:
        - src/jetank_ros_main/tools/base_calib.py
        - src/jetank_ros_main/tools/base_safety.py
        - src/jetank_ros_main/test/test_base_calib.py
        - src/jetank_ros_main/test/test_base_safety.py
      steps:
        - "Create tools/base_calib.py: RECORD_KINDS schema, State / Wall / Fit types, the frozen numerics (standard library only, no rclpy, Python 3.10 syntax)"
        - "Create tools/base_safety.py: schedules, foreign and warm-up rules, abort_reason, next_command, rest_confirmed"
        - "Create test/test_base_calib.py (52 named tests) and test/test_base_safety.py (20 named tests)"
        - "After the hardware gate this unit may be reopened for base_safety.py only"
      acceptance:
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run -q python -m pytest src/jetank_ros_main/test/test_base_calib.py src/jetank_ros_main/test/test_base_safety.py -q"
          expect: "exit 0; 0 failed, 0 skipped"
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run -q python -m pytest --collect-only -q src/jetank_ros_main/test/test_base_calib.py src/jetank_ros_main/test/test_base_safety.py | grep -c '::test_'"
          expect: "at least 72"
        - cmd: "cd /home/koen/workspaces/ros2_ws && /usr/bin/python3 -c \"import importlib.util as u; s=u.spec_from_file_location('c','src/jetank_ros_main/tools/base_calib.py'); m=u.module_from_spec(s); s.loader.exec_module(m); print(len(m.RECORD_KINDS))\""
          expect: "13 (imports under system Python 3.10)"
        - cmd: "cd /home/koen/workspaces/ros2_ws/src/jetank_ros_main && ~/.pixi/bin/pixi run -q python -m pytest test/test_flake8.py test/test_pep257.py -q"
          expect: "2 passed"
    - id: check-odom
      covers: [F2.4-rest]
      repo: src/jetank_ros_main
      depends_on: []
      owns_files:
        - src/jetank_ros_main/tools/robot_check.py
        - src/jetank_ros_main/test/test_robot_check_helpers.py
      steps:
        - "load_motor_params(path=None) also returns odom_linear_scale, duty_intercept_straight, use_imu_yaw (bool on every path)"
        - "expected_odom returns a band (desaturation cap, odom_linear_scale, upper bound); row 5a.5 uses it"
        - "Add spin_applied_ok; row 5a.5 turns use it when use_imu_yaw is true"
        - "Add the helper tests; the 8 existing tests still pass"
      acceptance:
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run -q python -m pytest src/jetank_ros_main/test/test_robot_check_helpers.py -q"
          expect: "exit 0; at least 16 passed, 0 failed, 0 skipped"
        - cmd: "cd /home/koen/workspaces/ros2_ws && /usr/bin/python3 src/jetank_ros_main/tools/robot_check.py --help"
          expect: "exit 0, usage text (no hardware access)"
        - cmd: "cd /home/koen/workspaces/ros2_ws/src/jetank_ros_main && ~/.pixi/bin/pixi run -q python -m pytest test/test_flake8.py test/test_pep257.py -q"
          expect: "2 passed"
    - id: calib-launch
      covers: [F4-stack]
      repo: src/jetank_ros_main
      depends_on: []
      owns_files:
        - src/jetank_ros_main/launch/base_calibration.launch.py
        - src/jetank_ros_main/test/test_base_calibration_launch.py
      steps:
        - "Create the launch file: controller_overrides, web_arguments, build_actions; robot_controller with yaml then overrides, respawn off, no Shutdown on the node; all-off with /usr/sbin/i2cset and a success / failure log line; Shutdown after the all-off; IMU, lidar, web with 0.0 limits"
        - "Create the 10 launch tests (import only; never start the node)"
      acceptance:
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run -q python -m pytest src/jetank_ros_main/test/test_base_calibration_launch.py -q"
          expect: "exit 0; 10 passed, 0 failed, 0 skipped"
        - cmd: "cd /home/koen/workspaces/ros2_ws && ROS_DOMAIN_ID=77 ~/.pixi/bin/pixi run -q ros2 launch src/jetank_ros_main/launch/base_calibration.launch.py --show-args"
          expect: "lists pwm_frequency, max_duty, raw, left_alpha, right_alpha, web, lidar; starts no node"
        - cmd: "cd /home/koen/workspaces/ros2_ws/src/jetank_ros_main && ~/.pixi/bin/pixi run -q python -m pytest test/test_flake8.py test/test_pep257.py -q"
          expect: "2 passed"
    - id: web-limits
      covers: [F4-web-limits]
      repo: src/jetank_ros_main
      depends_on: []
      owns_files:
        - src/jetank_ros_main/launch/unified.launch.py
      steps:
        - "unified.launch.py: pass-through arguments web_max_linear (0.5) and web_max_angular (1.0) to web_control.launch.py; nothing else"
      acceptance:
        - cmd: "cd /home/koen/workspaces/ros2_ws && ROS_DOMAIN_ID=77 ~/.pixi/bin/pixi run -q ros2 launch jetank_ros_main unified.launch.py --show-args"
          expect: "lists web_max_linear (default 0.5) and web_max_angular (default 1.0); starts no node"
        - cmd: "cd /home/koen/workspaces/ros2_ws/src/jetank_ros_main && ~/.pixi/bin/pixi run -q python -m pytest test/test_flake8.py test/test_pep257.py -q"
          expect: "2 passed"
    - id: calib-static
      covers: [F4-loop, F4-tool-static]
      repo: src/jetank_ros_main
      depends_on: [calib-math]
      owns_files:
        - src/jetank_ros_main/tools/base_loop.py
        - src/jetank_ros_main/test/test_base_loop.py
        - src/jetank_ros_main/tools/base_staircase.py
        - src/jetank_ros_main/test/test_base_staircase.py
      steps:
        - "Create tools/base_loop.py: Io protocol, RosIo (rclpy init without its signal handlers, deque callbacks, draining poll, injectable topic names), run_schedule with warm-up, own signal handlers, guarded zeros, rest confirmation, exit codes"
        - "Create test/test_base_loop.py with the 12 named tests; the one real-rclpy test uses ROS_DOMAIN_ID=77, ROS_LOCALHOST_ONLY=1 and the topic /f4_selftest_cmd_vel"
        - "Create tools/base_staircase.py: parser with every sub-command name, preflight (with --mode, --stop-test), measure (--gyro, --wall, --odom), fit (with --check-yaml, --check-complete, --accept-low-confidence), selftest"
        - "Create test/test_base_staircase.py with the 13 named tests"
      acceptance:
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run -q python -m pytest src/jetank_ros_main/test/test_base_loop.py src/jetank_ros_main/test/test_base_staircase.py -q"
          expect: "exit 0; 0 failed, 0 skipped"
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run -q python -m pytest --collect-only -q src/jetank_ros_main/test/test_base_loop.py src/jetank_ros_main/test/test_base_staircase.py | grep -c '::test_'"
          expect: "at least 25"
        - cmd: "cd /home/koen/workspaces/ros2_ws && /usr/bin/python3 src/jetank_ros_main/tools/base_staircase.py --help && /usr/bin/python3 src/jetank_ros_main/tools/base_staircase.py selftest"
          expect: "exit 0 for both (system Python, no ROS)"
        - cmd: "cd /home/koen/workspaces/ros2_ws/src/jetank_ros_main && ~/.pixi/bin/pixi run -q python -m pytest test/test_flake8.py test/test_pep257.py -q"
          expect: "2 passed"
    - id: hw-gate
      covers: [P1, P2, P3, P4, G1, G2, G2b, G3, G4, G5, V1, V2]
      repo: src/jetank_ros_main
      depends_on: [calib-static, calib-launch]
      owns_files:
        - src/jetank_ros_main/test/fixtures/f4
      steps:
        - "USER: visit 1, all steps. The tracks are never commanded (zero Twists only)"
        - "Copy the logs of G1-G5, V1, V2 to test/fixtures/f4"
        - "Record every result; a FAIL changes the calib-motion brief or reopens base_safety.py before that unit starts"
      acceptance:
        - cmd: "user-run: preflight, stop-test (joystick, D-pad, arrow key), stop-test with the SSH session closed, stop-test with Ctrl-C, stale-sensor drill, kill -9 all-off drill, measure --gyro, measure --wall"
          expect: "all PASS: foreign zero seen three times; SIGHUP and SIGINT exits with 5 zeros published; scan and IMU stale aborts; all-off written and bit 4 set; gyro +/-684..756 deg with the right sign; wall +0.235..0.265 m and +0.47..0.53 m"
    - id: calib-motion
      covers: [F4-tool-motion]
      repo: src/jetank_ros_main
      depends_on: [hw-gate]
      owns_files:
        - src/jetank_ros_main/tools/base_motion.py
        - src/jetank_ros_main/test/test_base_motion.py
      steps:
        - "Create tools/base_motion.py: sub-commands hold, breakaway, probe, trim, sweep, return, kickstart, verify on top of base_loop.run_schedule; one typed yes per run; PASS / FAIL records"
        - "Do not edit base_loop.py"
        - "Create test/test_base_motion.py with the 13 named tests (fake Io, fake clock, gate fixtures)"
        - "Do not run any motion sub-command"
      acceptance:
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run -q python -m pytest src/jetank_ros_main/test/test_base_motion.py src/jetank_ros_main/test/test_base_loop.py src/jetank_ros_main/test/test_base_staircase.py -q"
          expect: "exit 0; 0 failed, 0 skipped"
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run -q python -m pytest --collect-only -q src/jetank_ros_main/test/test_base_motion.py | grep -c '::test_'"
          expect: "at least 13"
        - cmd: "cd /home/koen/workspaces/ros2_ws && git -C src/jetank_ros_main diff --stat -- tools/base_loop.py | wc -l"
          expect: "0 (the loop file is unchanged by this unit)"
        - cmd: "cd /home/koen/workspaces/ros2_ws/src/jetank_ros_main && ~/.pixi/bin/pixi run -q python -m pytest test/test_flake8.py test/test_pep257.py -q"
          expect: "2 passed"
    - id: hw-calibration
      covers: [F4.1, F4.2, F4.3, F4.4, F4.5, F4.6, F4.7, F4.8, F4.9a, F4.9b, F4.9c, gate]
      repo: src/jetank_motor_control
      depends_on: [calib-motion, check-odom, web-limits]
      owns_files:
        - src/jetank_motor_control/config/motor_params.yaml
        - src/jetank_ros_main/launch/robot_hw.launch.py
      steps:
        - "USER: visit 2 preparation, breakaway and the stop drill, PWM comparison (1526, 254, 100, 1526), trim rounds, probes, sweep segments with returns and repeats for both modes, decision point N2 if needed"
        - "Agent reads result.json and proposed_motor_params.yaml; user approves the numbers (and any low-confidence fit explicitly)"
        - "F4.8: write the 14 keys and odom_linear_scale 1.0 in one edit; fit --check-yaml; robot_hw.launch.py gets web_max_linear / web_max_angular with the printed values"
        - "USER: kickstart, verify, web-driven F4.9c with measure --odom, then check --motion with the tracks off the ground"
        - "Record the gate answer; fit --check-complete"
      acceptance:
        - cmd: "user-run: base_staircase.py fit --check-yaml"
          expect: "exit 0 (14 keys as proposed, odom_linear_scale 1.0)"
        - cmd: "user-run: base_staircase.py kickstart, verify --distance 0.5, verify --angle 90, measure --odom (web-driven)"
          expect: "exit 0 each; 10 of 10 starts; odom / real within 0.8-1.2; signed 72-108 deg; n = 3 per direction"
        - cmd: "user-run: pixi run check --motion (tracks off the ground)"
          expect: "rows 5a.2 driver outputs, 5a.3, 5a.5 PASS for all four directions"
        - cmd: "user-run: base_staircase.py fit --check-complete"
          expect: "exit 0"
  waves:
    - [calib-math, check-odom, calib-launch, web-limits]
    - [calib-static]
    - [hw-gate]
    - [calib-motion]
    - [hw-calibration]
  shared_writes:
    - src/jetank_ros_main/plans/sim2real-test-plan.md
    - src/jetank_ros_main/plans/robustness-followup-plan.md
  join:
    - "Before wave 1: the orchestrator's separate fix of motor_controller.launch.py (/usr/sbin/i2cset, U7) is committed"
    - "After wave 2: run the pytest acceptance commands once more, commit jetank_ros_main (tools, tests, launch files, this plan), no push"
    - "After wave 3: commit the gate fixtures; if the gate reopened base_safety.py, re-run the calib-math acceptance first"
    - "After wave 4: commit base_motion"
    - "Add the link line to this plan in robustness-followup-plan.md section 4, note there that F4.9 arcs, F4.10 and F4.11 stay open, and mark the F2.4 row of sim2real-test-plan.md as done (commit 1b3965b)"
    - "After hw-calibration: commit jetank_motor_control (motor_params.yaml with the 14 keys and odom_linear_scale 1.0) and jetank_ros_main (robot_hw.launch.py web limits), no push"
    - "Append the F4 implementation log (numbers, pack voltages, gate answer) to sim2real-test-plan.md"
    - "Tell the user to restart the bring-up"
```
