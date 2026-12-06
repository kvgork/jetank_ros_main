# SLAM drift: IMU yaw in odometry, slam_toolbox tuning, charging indicator

Date: 2026-12-06. Session: 20261206-134239-slam-imu-yaw. Mode: implementation. Lane: full.
Workspace: `/home/koen/workspaces/ros2_ws` (pixi). All repos on branch `fix/real-robot-bringup-2026-11`.
Revision 3: critic rounds 1 and 2 and the 4-reviewer panel are applied in the sections below (no separate amendments list).

## Goal

SLAM maps on the real robot shift because `/odom` integrates the commanded twist (no encoders), and the current slam_toolbox loop-closure distances switch off loop closure indoors.

1. **P1**: take the yaw rate from the IMU gyro in `robot_controller` odometry.
2. **P2**: tune `slam_toolbox.yaml`: re-enable loop closure for room-sized spaces, and let scan matching correct the remaining translation error.
3. **P3**: show in the web UI whether the robot is charging (side request).

## Rules for every unit

- No robot motion. Do not stop or restart the bring-up on `ROS_DOMAIN_ID=42`. No hardware-test MCP servo tools.
- **Never execute a scratch-built `robot_controller`** on any domain: its constructor opens I2C bus 7 and writes the PCA9685 that the live node drives.
- Run everything through pixi from the workspace root (`~/.pixi/bin/pixi run ...`). Never use system-ROS colcon. Builds use `--parallel-workers 1` (the live 50 Hz control tick shares the CPU).
- Any `ros2` CLI call sets a domain other than 42 unless it is a passive read requested by the orchestrator.
- No commits inside a unit. Commits happen after the join, one repo at a time, no push.
- Temporary files only under `.agent-state/20261206-134239-slam-imu-yaw/scratch/<unit-id>/`.
- New C++ follows the style of the neighbouring files: `colcon test` also runs the ament linters (uncrustify, cppcheck, lint_cmake) for `jetank_motor_control`.
- Config files (`motor_params.yaml`, `slam_toolbox.yaml`) are installed as symlinks, so edits are live at once: units must not change the meaning of an existing `motor_params.yaml` key (new keys only; the old binary ignores undeclared keys).

## Facts the plan rests on

| Fact | Source |
|---|---|
| `rclcpp::spin(node)`: single-threaded executor, so no lock is needed | `robot_controller.cpp:632`, comment `:165-168` |
| Odometry integrates `cur_ang_vel_` at `:500`, `:503`, reports it at `:519` | `robot_controller.cpp:485-536` |
| `cur_*_vel_` is zero while a track is in a kick or floored, although the motors are driven | `robot_controller.cpp:415-426` |
| `batteryTick` publishes `current = NaN`, status `UNKNOWN`; 1 Hz cycle (50 × 20 ms ticks) | `robot_controller.cpp:449-483` |
| `Ina219::readShuntMv()` returns millivolts; shunt LSB 10 µV | `ina219.hpp:40-44`, `:120-125` |
| gtest registration pattern; `sensor_msgs` already linked | `CMakeLists.txt:49`, `:103-127` |
| Live CMake caches (motor_control, navigation) have `BUILD_TESTING=ON`, Release; live `colcon test-result` for motor_control: 150 tests, 0 errors, 0 failures, 20 skipped (cppcheck) | critic round 2 (read-only `colcon test-result`) |
| IMU driver publishes `imu/data_raw` reliable depth 10, raw chip axes; with 0 subscribers it skips the I2C read | `icm20948_node.cpp:96`, `:330-336`, publish early return |
| **IMU measured at rest (2026-12-06, 6 s / 600 samples, robot still):** 100.0 Hz; gyro mean (−0.0022, +0.0197, −0.0027) rad/s, std (0.0028, 0.0024, 0.0028); accel mean (−0.035, −9.947, −0.925), norm 9.84–10.14; yaw-rate std 0.0024 rad/s | orchestrator capture `scratch/orch/gyro.csv`; matches sim2real reviewer's 3 probes |
| An earlier single sample gave gyro (0.0007, −0.014, −0.030): the bias differed by ~0.036 rad/s between readings (cause unknown) | orchestrator, earlier in this session |
| Up is chip −Y, ~5° tilt; URDF `imu_link` orientation (rpy 0) is wrong and not used | accel mean above; `imu.xacro:30-34` |
| Installed slam_toolbox 2.6.10. Async node gates scans on time and distance only (no heading term) | `.pixi/envs/default/share/slam_toolbox/package.xml`; `slam_toolbox_common.cpp:502-547` |
| Karto penalty `1 − 0.2·d²/variance_penalty`; window `correlation_search_space_dimension` = full width | `Mapper.cpp:53`, `:671-677`, `:498`, `:579-581` |
| `link_scan_maximum_distance 10` / `loop_search_maximum_distance 15` disable near-chain links and loop closure in spaces under ~10–15 m (upstream defaults 1.5 / 3.0) | `Mapper.cpp:1683-1793`, `:1960-2000`; upstream `mapper_params_online_async.yaml:48-49,62` |
| NaN beams are ignored (no clearing) but still count in the response denominator (max response ≈ 0.78 with 80° blanked) | `Karto.h:5660-5670`, `:6169-6172`; `Mapper.cpp:1183-1204` |
| `slam_toolbox.yaml` is shared with the sim (same sector filter there) | `slam.launch.py:23`; `gazebo.launch.py:143-165` |
| `/odom` consumers besides SLAM: Nav2, `base_approach_node.py:163`, `grasp_server.py:510`, `mobile_grasp_coordinator.py:94` | sim2real reviewer (grep) |
| Shunt register ≈ −0.11..−0.13 mV unplugged (possibly offset only) | `i2cget -y 7 0x41 0x01 w`, 2026-12-06 |

## Decisions (user, 2026-12-06)

1. Yaw axis = gravity projection (no hard-coded axis).
2. Arm (S1 / camera chain) contamination deferred to the follow-up plan.
3. Higher `distance_variance_penalty` = trust scan matching more (0.5 → 1.0).
4. Motion gate + zero-velocity hold while stationary.
5. Charging badge ships hidden until a plug-in test sets the sign.
6. Recovery is **swap-on-accept** (R9): IMU yaw never drops out mid-turn.
7. P2 re-enables loop closure (link 1.5 m, loop search 3 m, loop window 8 m, scan buffer 20, link match 0.2, scan window 0.7 m).
8. One shared `slam_toolbox.yaml` for sim and robot.

Other deviations from the original request: current = `shunt_mV / 1000 / ohms`; "stationary" uses the applied duty, not `cur_*_vel_`; P1 and P3a are one unit because they share files; the `motor-control` unit builds in a scratch base.

## Unit `motor-control` (P1 + P3a)

### P1 header contract: `include/jetank_motor_control/odom_yaw.hpp`

Pure header, no ROS includes, namespace `jetank_motor_control`, guard `JETANK_MOTOR_CONTROL__ODOM_YAW_HPP_`. Times are `double` seconds on the steady clock. Sample counts assume the measured 100 Hz.

```cpp
struct Vec3 {double x, y, z;};
struct OdomYawParams
{
  double stale_timeout_s = 0.2;
  double settle_s = 0.5;               // stationary this long before samples calibrate
  int calib_samples = 100;             // window length, ~1 s at 100 Hz
  double ema_alpha = 0.002;            // bias/up EMA after calibration (~5 s at 100 Hz)
  double accel_min = 8.5, accel_max = 11.0;  // m/s^2, plausible gravity norm
  double window_gate_rad_s = 0.15;     // |gyro| limit for samples in a calibration window
  double window_std_max_rad_s = 0.01;  // per-axis gyro std limit of a window (measured noise 0.0028)
  double still_gate_rad_s = 0.03;      // |gyro - bias| limit for EMA updates and the hold
  double recal_after_s = 5.0;          // stationary + gate-rejected this long -> look for a new window
};
struct YawRate {double rate; bool from_imu;};
class OdomYaw
{
public:
  explicit OdomYaw(const OdomYawParams & p = OdomYawParams());
  void setStationary(bool stationary, double t_s);   // since-time set only on false->true
  void addSample(const Vec3 & gyro, const Vec3 & accel, double t_s);
  YawRate takeYawRate(double commanded_ang, double t_s);  // consumes the accumulator (R7)
  bool calibrated() const;
  int recalibrations() const;          // count of R9 swaps
  double lastWindowMaxStd() const;     // max per-axis std of the last rejected/accepted window (NaN if none)
  Vec3 bias() const;                   // (0,0,0) before calibration
  Vec3 up() const;                     // (0,0,1) before calibration
};
```

Rules:

- **R1** `addSample` drops a sample with any non-finite component; a dropped sample does not refresh the stale timer.
- **R2** "Settled" = stationary has been true continuously for at least `settle_s`. Repeated `setStationary(true)` calls do not restart the settle time; `setStationary(false)` resets it and resets any window in progress.
- **R3** Window samples: a sample joins a calibration window only when settled, `|gyro| < window_gate_rad_s` and its accel norm is in `[accel_min, accel_max]`. Any other sample (or `setStationary(false)`) restarts the window.
- **R4** First calibration: when a window reaches `calib_samples` samples, accept it if every gyro axis std is below `window_std_max_rad_s`; bias = mean gyro, up = normalised mean accel. Otherwise discard and restart. `calibrated()` is true from the first accepted window.
- **R5** After calibration, a settled sample with `|gyro − bias| < still_gate_rad_s` and plausible accel updates bias and up by EMA (`ema_alpha`); an implausible accel skips both (as implemented).
- **R6** `takeYawRate` returns `{commanded_ang, false}` when not calibrated or when the newest valid sample is older than `stale_timeout_s`.
- **R7** Otherwise it returns `{mean of dot(gyro − bias, up) over the samples since the previous call, true}`; with no new sample it reuses the latest sample's value.
- **R8** Zero-velocity hold: when the latest sample is settled and passes the `still_gate_rad_s` test, return `{0.0, true}`. Not stationary, or stationary but not yet settled: no hold.
- **R9** Swap-on-accept recovery: when calibrated, settled, and samples have failed the R5 still-gate for `recal_after_s` continuously, start collecting a candidate window under R3/R4. The current calibration and IMU yaw stay active meanwhile. When a candidate window is accepted, replace bias and up together and increment `recalibrations()`. The rejection timer resets on `setStationary(false)` and on any sample that passes the still-gate.

### P1 steps

1. Create `src/jetank_motor_control/include/jetank_motor_control/odom_yaw.hpp` per the contract.
2. Create `src/jetank_motor_control/test/test_odom_yaw.cpp` (pattern `test_duty_map.cpp`). Use small helper loops; sample time step 0.01 s. Cases (21; `HoldClearedOnStationaryChange` and `NoSwapBeforeRecalAfter` added after code review):
   - `DefaultsMatchContract`: default `OdomYawParams` equal the values above.
   - `BiasRemoved`: calibrate with gyro (−0.0022, 0.0197, −0.0027), accel (−0.035, −9.947, −0.925); not stationary, gyro = bias gives rate ≈ 0 (1e-9).
   - `UpMinusYMount`: accel (−0.035, −9.947, −0.925): `up()` ≈ (−0.0035, −0.9957, −0.0926) (1e-3).
   - `SignPlusZUp`: accel (0, 0, +9.81), bias 0; not stationary, gyro (0, 0, +0.5) gives +0.5.
   - `SignMinusYUp`: accel (0, −9.81, 0), bias 0; not stationary, gyro (0, −0.5, 0) gives +0.5 (CCW seen from above is positive).
   - `NoCalibrationFallsBack`: 99 window samples give `{commanded, false}`.
   - `StaleFallsBack`: last valid sample 0.25 s old gives `{commanded, false}`; 0.15 s gives `from_imu`.
   - `NonFiniteDoesNotRefreshStale`: valid sample at t, NaN sample at t + 0.25, query at t + 0.25 gives `{commanded, false}`.
   - `ImplausibleAccelRejected`: accel norm 5 and 15 never calibrate.
   - `SettleTimeRespected`: samples in the first 0.5 s after stopping do not join a window.
   - `RepeatedSetStationaryKeepsSettle`: `setStationary(true)` every 0.02 s for 2 s still calibrates.
   - `WindowRestartsOnInterruption`: 60 window samples, one sample with `|gyro|` 0.2, 60 more: not calibrated.
   - `HighVarianceWindowDiscarded`: a window with a 0 → 0.1 rad/s ramp on one axis (std ≈ 0.029) is discarded; a following still window calibrates with the still bias.
   - `HoldOnlyWhenSettled`: calibrated; not stationary, gyro = bias + 0.02·up gives 0.02; stationary for 0.3 s with the same sample gives 0.02; settled gives exactly 0.0.
   - `HandRotationNotAbsorbed`: calibrated, settled, gyro = bias + 0.5·up for 3 s: bias unchanged (1e-9), rate +0.5.
   - `LongHandRotationKeepsCalibration`: calibrated, settled, gyro = bias + 0.5·up for 8 s, queried every 0.02 s: integrated yaw 4.0 rad (±0.01), `recalibrations() == 0`, `from_imu` throughout.
   - `SwapOnAcceptReplacesWrongBias`: calibrated with bias off by 0.1 rad/s, then settled still samples at the true bias for 8 s: `recalibrations() == 1`, new bias = true bias (1e-3), and `from_imu` stayed true throughout.
   - `SlowDriftBarelyMovesBias`: calibrated, settled, gyro = bias + 0.02·up for 3 s: bias moves by < 0.01 rad/s.
   - `MeanOfSamplesSinceLastQuery`: rates 0.4 and 0.6 between two queries give 0.5; a query with no new sample returns the latest sample's value.
3. `CMakeLists.txt`: after the `test_ina219` lines (`:125-126`) add `ament_add_gtest(test_odom_yaw test/test_odom_yaw.cpp)` and `target_include_directories(test_odom_yaw PRIVATE include)`.
4. `src/jetank_motor_control/src/motor/robot_controller.cpp`:
   - Includes `<sensor_msgs/msg/imu.hpp>`, `"jetank_motor_control/odom_yaw.hpp"`.
   - Parameters next to `odom_rate` (`:78`): `use_imu_yaw` (bool, true), `imu_topic` (string, `/imu/data_raw`), `imu_stale_timeout` (double, 0.2; non-finite, ≤ 0 or > 5 goes through `bad()` to 0.2).
   - Inside `if (publish_odom_)` (`:181`) and only when `use_imu_yaw_`: create the subscription with `rclcpp::SensorDataQoS()` inside `try/catch`; on an exception (e.g. invalid topic name) log ERROR and set `use_imu_yaw_ = false` (motor control keeps running). The callback calls `odom_yaw_.addSample(...)` with the steady-clock receive time.
   - `controlTick`: after the duties are known (`:412-413`) call `odom_yaw_.setStationary(left_duty == 0.0 && right_duty == 0.0, t)`; in the `!motors_ok_` branch (`:376`) call `setStationary(true, t)`.
   - `publishOdometry`: `const YawRate yr = use_imu_yaw_ ? odom_yaw_.takeYawRate(cur_ang_vel_, t) : YawRate{cur_ang_vel_, false};` then use `yr.rate` at `:500`, `:503`, `:519`. After the change `publishOdometry` contains `cur_ang_vel_` only in that one line. Linear velocity stays commanded.
   - Logs (all with `_THROTTLE` where they can repeat): yaw-source change INFO/WARN at most once per 5 s; WARN once if no IMU sample 5 s after start; WARN every 30 s while samples arrive but `calibrated()` is false 10 s after the first sample, with `lastWindowMaxStd()`; INFO on calibration and on each swap with bias and up (3 decimals) and `recalibrations()`; INFO when the bias moved by > 0.005 rad/s since the last log (at most once per 60 s). Start-up message names `use_imu_yaw` and the topic.
5. `config/motor_params.yaml`: add the three parameters with defaults and one-line comments.
6. `src/jetank_ros_main/plans/robustness-followup-plan.md`, section "9. IMU frame" (line ~529, before "## 10." at ~555): (a) replace the two "Nothing consumes /imu/data_raw today" statements with "robot_controller consumes it for odometry yaw since 2026-12-06"; (b) add a bullet: the IMU sits on the camera module at the end of the arm chain (URDF `camera_link` under `S1_link`), so arm rotation reads as base yaw and arm/camera tilt while driving leaves a stale `up`; a steady servo rotation during a > 5 s base stop can pass the R9 window checks and be swapped in as bias. Affected `/odom` consumers: slam_toolbox, Nav2, `base_approach_node.py`, `mobile_grasp_coordinator.py`, `grasp_server.py`. Until fixed, run mobile-grasp with `use_imu_yaw: false`. The vault design `05-Wiki/synthesis/jetank/jetank-ekf-odometry-guide.md` §3 calls an "arm parked" gate (joint_states tolerance + staleness) mandatory: reuse it, or move the IMU to the chassis. Deferred by user decision 2026-12-06.

### P3a steps (after P1, same unit)

1. `include/jetank_motor_control/ina219.hpp`, pure helpers:
   - `inline double ina219_current_a(double shunt_mv, double shunt_ohms)`: `shunt_mv * 1e-3 / shunt_ohms`; NaN when either is non-finite or `shunt_ohms <= 0`.
   - `enum class ChargeState {kUnknown, kCharging, kDischarging};`
   - `inline ChargeState classify_charge(double current_a, int charge_sign, double threshold_a)`: `kUnknown` when the current is non-finite, `charge_sign` not ±1, or threshold non-finite or < 0. Else with `c = charge_sign * current_a`: `c > threshold` charging, `c < −threshold` discharging, otherwise unknown (equality is unknown).
   - `struct ChargeDebounce {ChargeState update(ChargeState s);}`: output starts `kUnknown`; switches to a new state only after 3 **consecutive** identical inputs (any different input resets the count); this includes switching to `kUnknown`.
2. `test/test_ina219.cpp`: `CurrentFromShunt` (1.0 mV / 0.1 Ω = 0.01 A; −0.12 mV gives −0.0012 A; NaN and ohms ≤ 0 give NaN), `ClassifyCharge` (sign 0 unknown; both signs; `c == threshold` unknown; threshold 0; NaN; negative threshold), `ChargeDebounce` (initial unknown; C,C stays; C,C,C switches; C,C,D,C,C does not switch; 3 × unknown switches back to unknown).
3. `robot_controller.cpp`:
   - Parameters: `ina219_shunt_ohms` (0.1, UNVERIFIED), `ina219_charge_sign` (int, 0 = not configured; outside {−1, 0, 1} becomes 0), `charge_current_threshold_a` (0.05; non-finite or < 0 through `bad()`).
   - `batteryTick` (`:449`): also push `ina_.readShuntMv()` into a second sample vector; `median_finite` at the end of the cycle.
   - When the voltage is not finite: `current = NaN`, status UNKNOWN. Otherwise `current = ina219_current_a(...)`, multiplied by `charge_sign` when it is ±1 (then positive = charging, as in `sensor_msgs/BatteryState`); with sign 0 the raw (uncalibrated) sign is published for the plug-in test.
   - `power_supply_status` from `ChargeDebounce::update(classify_charge(...))`: CHARGING = 1, DISCHARGING = 2, UNKNOWN = 0 (`sensor_msgs::msg::BatteryState::POWER_SUPPLY_STATUS_*` constants).
4. `motor_params.yaml`: add the three parameters; comment that `ina219_charge_sign: 0` keeps the status UNKNOWN and the published current uncalibrated until the plug-in test.

### Acceptance (`motor-control`)

Build in a scratch base so the live `build/` and `install/` stay untouched until the join:

```bash
cd /home/koen/workspaces/ros2_ws && S=.agent-state/20261206-134239-slam-imu-yaw/scratch/motor-control && ~/.pixi/bin/pixi run bash -c "colcon build --parallel-workers 1 --build-base $S/build --install-base $S/install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON --packages-select jetank_motor_control && colcon test --build-base $S/build --install-base $S/install --packages-select jetank_motor_control && colcon test-result --test-result-base $S/build/jetank_motor_control --verbose"
```

Expected: `Summary: 1 package finished`; last line `Summary: <N> tests, 0 errors, 0 failures, <K> skipped` (skips come from cppcheck, as on the live build).

```bash
cd /home/koen/workspaces/ros2_ws && R=.agent-state/20261206-134239-slam-imu-yaw/scratch/motor-control/build/jetank_motor_control/test_results/jetank_motor_control && grep -o '<testsuites[^>]*>' $R/test_odom_yaw.gtest.xml $R/test_ina219.gtest.xml
```

Expected: `test_odom_yaw` shows `tests="21" failures="0" disabled="0" errors="0"`; `test_ina219` shows `tests="7"` with 0 failures, 0 disabled, 0 errors.

```bash
cd /home/koen/workspaces/ros2_ws/src/jetank_motor_control && awk '/void publishOdometry/,/^  }$/' src/motor/robot_controller.cpp | grep -c 'cur_ang_vel_' && ~/.pixi/bin/pixi run python -c "import yaml; p=yaml.safe_load(open('config/motor_params.yaml'))['robot_controller']['ros__parameters']; print(p['use_imu_yaw'], p['imu_topic'], p['imu_stale_timeout'], p['ina219_charge_sign'], p['ina219_shunt_ohms'], p['charge_current_threshold_a'])"
```

Expected: `1`, then `True /imu/data_raw 0.2 0 0.1 0.05`. (If the yaml's top-level node key differs from `robot_controller`, use the existing key and say so.)

## Unit `slam-tuning` (P2)

File: `src/jetank_navigation/config/slam/slam_toolbox.yaml`. Each changed key gets a short reason comment.

| Key | Old | New | Reason |
|---|---|---|---|
| `link_scan_maximum_distance` | 10.0 | 1.5 | 10 m makes every chain reach the current scan in a home, so no near-chain links are ever made (upstream default 1.5) |
| `loop_search_maximum_distance` | 15.0 | 3.0 | 15 m treats every scan as already linked, so loop closure never gets a candidate indoors (upstream default 3.0) |
| `loop_search_space_dimension` | 12.0 | 8.0 | Upstream default; matched to the shorter loop search |
| `scan_buffer_size` | 10 | 20 | Keeps ~1 m of reference baseline with the halved travel distance (Karto: buffer ≈ buffer distance / travel distance) |
| `link_match_minimum_response_fine` | 0.1 | 0.2 | Near-chain links are matched without the odometry penalty; a stricter response limits wrong links once linking is active |
| `correlation_search_space_dimension` | 0.5 | 0.7 | Full width ±0.35 m: covers odometry error between processed scans when a track floors/kicks (odom then under-reports motion); kept below 1.0 to limit aliasing between parallel walls |
| `distance_variance_penalty` | 0.5 | 1.0 | Larger = weaker pull to the odometry pose (Karto `1 − 0.2·d²/penalty`) |
| `minimum_travel_distance` | 0.1 | 0.05 | Small slow robot: more frequent matches (only bites below ~0.09 m/s with `minimum_time_interval` 0.5) |
| header comment line 4 | "360 degree FOV" | "~280 degree FOV (front −40..+40° blanked)" | Matches the real scan |

Unchanged on purpose: `minimum_travel_heading: 0.2` (the async node does not gate on heading, so in-place spin yaw comes from `/odom`, i.e. P1), `angle_variance_penalty: 1.0`, `minimum_*_penalty`, `do_loop_closing: true`, `loop_match_*` thresholds (note: with 80° blanked the reachable response is ≈ 0.78, so they act ~28 % stricter), `minimum_time_interval: 0.5`, `max_laser_range: 12.0`, `use_scan_barycenter: true`.

Rollback: `git -C src/jetank_navigation checkout <previous commit> -- config/slam/slam_toolbox.yaml` (live at the next SLAM start). The file is shared with the sim; the user checks the next sim mapping run.

### Acceptance (`slam-tuning`)

```bash
cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run python -c "import yaml; p=yaml.safe_load(open('src/jetank_navigation/config/slam/slam_toolbox.yaml'))['slam_toolbox']['ros__parameters']; print(*[p[k] for k in ('link_scan_maximum_distance','loop_search_maximum_distance','loop_search_space_dimension','scan_buffer_size','link_match_minimum_response_fine','correlation_search_space_dimension','distance_variance_penalty','minimum_travel_distance','minimum_travel_heading','angle_variance_penalty','do_loop_closing')])"
```

Expected: `1.5 3.0 8.0 20 0.2 0.7 1.0 0.05 0.2 1.0 True`.

```bash
cd /home/koen/workspaces/ros2_ws && git -C src/jetank_navigation diff -U0 config/slam/slam_toolbox.yaml | grep -E '^[-+][^-+]' | grep -vE '^[-+]\s*#' | wc -l
```

Expected: `16` (8 keys × old/new lines; comment-only lines excluded; the header comment change is a comment).

Smoke test on an isolated domain (never 42); only the log lines written before the shutdown are judged:

```bash
cd /home/koen/workspaces/ros2_ws && D=.agent-state/20261206-134239-slam-imu-yaw/scratch/slam-tuning && mkdir -p $D && ~/.pixi/bin/pixi run bash -c "export ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1; L=$D/slam_smoke.log; setsid ros2 launch jetank_navigation slam.launch.py slam_params_file:=\$PWD/src/jetank_navigation/config/slam/slam_toolbox.yaml > \$L 2>&1 & P=\$!; sleep 15; echo DOMAIN=\$ROS_DOMAIN_ID; ros2 node list --no-daemon | grep -x /slam_toolbox; ros2 param get --no-daemon /slam_toolbox link_scan_maximum_distance; N=\$(wc -l < \$L); kill -INT -- -\$P; sleep 5; kill -KILL -- -\$P 2>/dev/null; echo BAD_LINES=\$(head -n \$N \$L | grep -ciE 'error|exception|process has died')"
```

Expected: `DOMAIN=77`, `/slam_toolbox`, `Double value is: 1.5`, `BAD_LINES=0`. This proves the file parses and the parameters are declared, not the matcher behaviour (that needs scans; hardware check 5).

## Unit `web-charging` (P3b)

Contract with `motor-control`: `BatteryState.power_supply_status` 1 = charging, 2 = discharging, anything else = unknown.

1. `src/jetank_web_control/jetank_web_control/web_control_node.py`:
   - Module constants `POWER_SUPPLY_STATUS_CHARGING = 1`, `POWER_SUPPLY_STATUS_DISCHARGING = 2` (literals: the test stub of `BatteryState` has no constants).
   - Pure function next to `battery_level` (`:191`): `battery_charging(status, age_sec=0.0) -> Optional[bool]`: `None` when status is not an `int` (or is a `bool`), or when `not (age_sec <= BATTERY_STALE_SEC)`; `True` for 1; `False` for 2; else `None`.
   - State (`:530`): `self._battery_status: Optional[int] = None`. `_on_battery` (`:1084`) stores `int(msg.power_supply_status)` when `msg.present`, else `None`, under the lock.
   - `get_battery` (`:1090`): read status inside the same `with` block as voltage and time; add `'charging': battery_charging(status, age)`.
2. `static/index.html`: after the battery badge (`:18`) add `<span id="charge-label" class="badge" style="display:none;color:#d29922" title="Charging">&#x26A1;</span>`.
3. `static/app.js` (`refreshBattery`, `:39-51`): `const c = document.getElementById('charge-label'); if (c) c.style.display = (b && b.charging === true) ? '' : 'none';` and hide it in the `catch` branch (same guard). The running node caches `index.html` but serves `app.js` live, so the guard keeps the old page working.
4. `test/test_battery.py`: parametrized `battery_charging` cases: 1 → True, 2 → False, 0/3/4 → None; `None`, `'x'`, `True`, `1.0` → None; age 5.1, inf, NaN → None; age 0 and 2.0 with status 1 → True. Count the tests before the change.

### Acceptance (`web-charging`)

```bash
cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run bash -c 'cd src/jetank_web_control && python -m pytest test/test_battery.py -q -k charging && python -m pytest test/test_battery.py -q'
```

Expected: first run `14 passed` (the cases above), second run `<11 + 14> passed`, no `failed`, no `skipped`.

```bash
cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run bash -c 'cd src/jetank_web_control && (command -v node >/dev/null && node --check static/app.js && echo JS_OK || echo NO_NODE) && python -m flake8 --max-line-length 99 jetank_web_control/web_control_node.py test/test_battery.py | wc -l'
```

Expected: `JS_OK` (or `NO_NODE`, then state it), then `0` flake8 findings in the changed lines (pre-existing findings in untouched lines: list them, do not fix).

## Join (orchestrator, after all units)

1. Copy the live binary for rollback: `cp build/jetank_motor_control/robot_controller .agent-state/20261206-134239-slam-imu-yaw/scratch/robot_controller.pre-join`.
2. One build of the live tree, last: `~/.pixi/bin/pixi run bash -c 'colcon build --parallel-workers 1 --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON --packages-select jetank_motor_control jetank_navigation jetank_web_control'`, then `colcon test` for the three and `colcon test-result --test-result-base build/<pkg> --verbose` per package. Expected: `3 packages finished`; each `0 errors, 0 failures` (cppcheck skips allowed; `test_battery` not skipped).
3. Tell the user to restart the bring-up promptly (a respawn before that would load the new binary).
4. Append to `src/jetank_ros_main/plans/sim2real-test-plan.md` a section `## Implementation log — 2026-12-06 (IMU yaw odometry, SLAM loop closure + tuning, charging indicator; no motion)`.
5. Commit serially, no push, branch `fix/real-robot-bringup-2026-11`: `jetank_motor_control` (IMU yaw; battery current), `jetank_navigation`, `jetank_web_control`, `jetank_ros_main` (this plan, the robustness edit, the log).

## Hardware checks (user, after restarting the bring-up; arm parked and still throughout)

1. Log: IMU calibration INFO (bias ≈ (−0.002, 0.020, −0.003), up ≈ (0, −1, −0.09)) and yaw source = IMU within ~2 s, robot still. `ros2 topic hz /imu/data_raw` ≈ 100 Hz.
2. Hand-rotate 90° CCW (seen from above), at a normal pace (complete it within ~5 s): odom yaw +90° ± 10°; then back −90°: returns to ≈ 0° ± 5°. Wrong sign: set `use_imu_yaw: false` and report.
3. Gate: no Nav2, mobile-grasp or `base_approach` until checks 1–2 pass.
4. Staged first drive, low speed, web stop at hand: spin 360° in place (both directions) against a floor mark: odom yaw within ±15°; drive 1 m straight: odom yaw change < 5°. Watch the log for yaw-source flapping.
5. Mapping run: record `ros2 bag record /scan /odom /imu/data_raw /tf /tf_static /cmd_vel`. Pause 2–3 s every few minutes (bias refresh). Expect "Loop closed"/link activity in the slam log when revisiting. Rollback triggers: map→odom jump > 0.3 m between consecutive updates, or `slam_toolbox` > 90 % of one core for 30 s → revert the yaml.
6. Bias stability: compare the logged bias at start, after 15–30 min, and after a power cycle; a change > 0.03 rad/s is worth reporting.
7. **Plug-in test** (pack not full; robot idle, motors off; ≥ 10 readings per state): `ros2 topic echo /battery_state --field current` and `--field voltage`, unplugged, then plugged in.
   - If the plugged-in |current| is clearly above the unplugged one: set `ina219_charge_sign` so the plugged-in value becomes positive, and `charge_current_threshold_a` between the two magnitudes; restart; verify plugged → `"charging": true` and ⚡ visible, unplugged → `false`/`null` and hidden.
   - If not: the INA219 cannot see charging; leave the sign at 0. Fallback for later: bus-voltage step.
   - Near full charge (CV taper) the current falls below the threshold and the badge disappears: expected.
8. Sim: the next sim mapping run (`sim_demo` with SLAM) still builds a clean map.

## Rollback

- IMU yaw: `use_imu_yaw: false` in `src/jetank_motor_control/config/motor_params.yaml`, restart the bring-up.
- Binary: `scratch/robot_controller.pre-join` (or rebuild from the previous `jetank_motor_control` commit).
- SLAM: revert `slam_toolbox.yaml` (see P2).
- Charging: `ina219_charge_sign: 0`.

## Known limitations (deferred)

- The IMU sits at the end of the arm chain: arm rotation reads as base yaw; arm/camera tilt while driving leaves a stale up; a steady servo rotation during a long base stop can be swapped in as bias (R9). Mobile-grasp should run with `use_imu_yaw: false` until the follow-up.
- While stationary with a bias error above the still-gate, yaw from the IMU integrates that error until R9 swaps (≤ 5 s + 1 s).
- The bias is frozen while driving; long runs need short stops.
- Translation stays open-loop (and reads zero while a track floors/kicks); only scan matching corrects it. slam_toolbox does not deskew scans taken while turning.
- Odometry covariance is unchanged.
- Thresholds (`window_std_max`, gates) are compile-time; tuning needs a rebuild.
- A slow external rotation (0.03–0.15 rad/s) lasting > 5 s while the base is stopped is swapped in as bias and mostly lost (code review F3).
- Follow-up tests (code review F4): R9 timer reset on a still sample / on `setStationary(false)`, stale `>` vs `>=`, up renormalisation in the EMA.

## Execution Shape

```yaml
execution_shape:
  units:
    - id: motor-control
      covers: [P1, P3a]
      repo: src/jetank_motor_control
      depends_on: []
      owns_files:
        - src/jetank_motor_control/include/jetank_motor_control/odom_yaw.hpp
        - src/jetank_motor_control/test/test_odom_yaw.cpp
        - src/jetank_motor_control/include/jetank_motor_control/ina219.hpp
        - src/jetank_motor_control/test/test_ina219.cpp
        - src/jetank_motor_control/CMakeLists.txt
        - src/jetank_motor_control/src/motor/robot_controller.cpp
        - src/jetank_motor_control/config/motor_params.yaml
        - src/jetank_ros_main/plans/robustness-followup-plan.md
      steps:
        - "Create odom_yaw.hpp per the header contract (rules R1-R9, swap-on-accept)"
        - "Create test_odom_yaw.cpp with the 21 listed cases"
        - "CMakeLists.txt: register test_odom_yaw after test_ina219"
        - "robot_controller.cpp: params use_imu_yaw / imu_topic / imu_stale_timeout, guarded Imu subscription (SensorDataQoS, try/catch), setStationary in controlTick, takeYawRate in publishOdometry, throttled logs per P1 step 4"
        - "motor_params.yaml: document the three IMU params"
        - "robustness-followup-plan.md: section 9 consumer statements fixed + arm-chain bullet"
        - "ina219.hpp: ina219_current_a, ChargeState, classify_charge, ChargeDebounce"
        - "test_ina219.cpp: CurrentFromShunt, ClassifyCharge, ChargeDebounce"
        - "robot_controller.cpp batteryTick: median shunt, current (NaN when voltage invalid), debounced power_supply_status; params ina219_shunt_ohms / ina219_charge_sign / charge_current_threshold_a"
        - "motor_params.yaml: document the three battery params (ina219_charge_sign: 0)"
      acceptance:
        - cmd: "cd /home/koen/workspaces/ros2_ws && S=.agent-state/20261206-134239-slam-imu-yaw/scratch/motor-control && ~/.pixi/bin/pixi run bash -c \"colcon build --parallel-workers 1 --build-base $S/build --install-base $S/install --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON --packages-select jetank_motor_control && colcon test --build-base $S/build --install-base $S/install --packages-select jetank_motor_control && colcon test-result --test-result-base $S/build/jetank_motor_control --verbose\""
          expect: "last line 'Summary: <N> tests, 0 errors, 0 failures, <K> skipped'"
        - cmd: "cd /home/koen/workspaces/ros2_ws && R=.agent-state/20261206-134239-slam-imu-yaw/scratch/motor-control/build/jetank_motor_control/test_results/jetank_motor_control && grep -o '<testsuites[^>]*>' $R/test_odom_yaw.gtest.xml $R/test_ina219.gtest.xml"
          expect: "test_odom_yaw tests=\"21\" failures=\"0\" disabled=\"0\" errors=\"0\"; test_ina219 tests=\"7\" failures=\"0\" disabled=\"0\" errors=\"0\""
        - cmd: "cd /home/koen/workspaces/ros2_ws/src/jetank_motor_control && awk '/void publishOdometry/,/^  }$/' src/motor/robot_controller.cpp | grep -c 'cur_ang_vel_'"
          expect: "1"
    - id: slam-tuning
      covers: [P2]
      repo: src/jetank_navigation
      depends_on: []
      owns_files:
        - src/jetank_navigation/config/slam/slam_toolbox.yaml
      steps:
        - "Apply the 8 key changes of the P2 table with reason comments; fix the FOV header comment"
        - "Run the yaml check, the diff-count check and the domain-77 smoke test (no colcon build)"
      acceptance:
        - cmd: "see P2 acceptance block 1 (yaml print)"
          expect: "1.5 3.0 8.0 20 0.2 0.7 1.0 0.05 0.2 1.0 True"
        - cmd: "see P2 acceptance block 2 (git diff count)"
          expect: "16"
        - cmd: "see P2 acceptance block 3 (domain-77 smoke test)"
          expect: "DOMAIN=77, /slam_toolbox, 'Double value is: 1.5', BAD_LINES=0"
    - id: web-charging
      covers: [P3b]
      repo: src/jetank_web_control
      depends_on: []
      owns_files:
        - src/jetank_web_control/jetank_web_control/web_control_node.py
        - src/jetank_web_control/static/index.html
        - src/jetank_web_control/static/app.js
        - src/jetank_web_control/test/test_battery.py
      steps:
        - "web_control_node.py: constants, battery_charging(status, age_sec), _battery_status (None when not present) under the lock, 'charging' key read in the same lock block"
        - "index.html: hidden charge-label badge after battery-label"
        - "app.js refreshBattery: null-guarded charge-label, shown only when b && b.charging === true, hidden in catch"
        - "test_battery.py: 14 parametrized battery_charging cases"
      acceptance:
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run bash -c 'cd src/jetank_web_control && python -m pytest test/test_battery.py -q -k charging && python -m pytest test/test_battery.py -q'"
          expect: "'14 passed', then '25 passed'; no failed, no skipped"
        - cmd: "cd /home/koen/workspaces/ros2_ws && ~/.pixi/bin/pixi run bash -c 'cd src/jetank_web_control && (command -v node >/dev/null && node --check static/app.js && echo JS_OK || echo NO_NODE) && python -m flake8 --max-line-length 99 jetank_web_control/web_control_node.py test/test_battery.py | wc -l'"
          expect: "JS_OK or NO_NODE; flake8 findings only in untouched lines"
  waves:
    - [motor-control, slam-tuning, web-charging]
  shared_writes:
    - src/jetank_ros_main/plans/sim2real-test-plan.md
  join:
    - "Copy live robot_controller to scratch (rollback)"
    - "One package-selected colcon build of the live tree (--parallel-workers 1, BUILD_TESTING=ON), colcon test + per-package test-result: 0 errors, 0 failures"
    - "Tell the user to restart bring-up"
    - "Append the 2026-12-06 implementation log to sim2real-test-plan.md"
    - "Commit serially per repo on fix/real-robot-bringup-2026-11, no push"
```
