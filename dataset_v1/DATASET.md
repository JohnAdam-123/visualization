# training_dataset_v1 — Jackal Anomaly Detection Dataset

Real (not synthetic) anomaly data collected by driving a Clearpath Jackal
(j100) autonomously through the AWS RoboMaker hospital world in Gazebo,
while live-injecting 4 fault types via ROS2 topic relays.

## Files

| File | Rows | Purpose |
|---|---|---|
| `training_dataset_v1_train.csv` | 7,539 | Training split |
| `training_dataset_v1_test.csv` | 7,680 | Test split |
| `training_dataset_v1.csv` | 15,219 | Both merged, unsplit (reference only — use the train/test files for modeling) |

Source runs: `anomaly_live_20260817_195245`, `anomaly_live_20260819_190401`
(both verified — see "Verification" below).

## Schema (23 columns)

| Column | Meaning |
|---|---|
| `source_run` | Which recording this row came from |
| `timestamp` | Seconds since that run's bag started (NOT a global clock — resets to 0 per run) |
| `imu_ax, imu_ay, imu_az` | Linear acceleration (m/s²), IMU |
| `imu_gx, imu_gy, imu_gz` | Angular velocity (rad/s), IMU |
| `odom_vx, odom_vy` | Linear velocity (m/s), wheel odometry |
| `odom_heading` | Yaw (rad), derived from odometry quaternion |
| `lidar_dmin` | Minimum valid range across the 2D scan (m) |
| `lidar_dfwd` | Range of the center (forward-facing) ray (m) |
| `{front,rear}_{left,right}_wheel_joint_effort` | Per-wheel joint torque (N·m), real `/joint_states`, never modified |
| `{front,rear}_{left,right}_wheel_joint_velocity` | Per-wheel joint angular velocity (rad/s), real, never modified |
| `label` | See below |

All values are direct message fields or standard lossless transforms
(yaw from quaternion, min/center-ray of the real scan) — no fabricated
columns (no motor-current or PWM proxy; Gazebo doesn't have those
sensors, see `extract_csv_4topics.py`'s docstring).

## Label mapping

| label | name | how it's produced |
|---|---|---|
| 0 | normal | baseline driving, no fault active |
| 1 | wheel_slip | odom vx/vy forced to ~0 while wheels keep turning (wheels are real, untouched — only the odometry view is faked, matching a real slip signature) |
| 2 | imu_drift | linearly-growing bias added to all 6 IMU channels |
| **3** | **MOTOR_FAILURE — NOT IMPLEMENTED, does not appear in this dataset.** True single-wheel command failure needs a `ros2_control` controller reconfiguration that wasn't built (`platform_velocity_controller` currently claims all 4 wheel interfaces). Don't assume 3 is "just not sampled" — it's genuinely absent. |
| 4 | lidar_blockage | scan ranges overridden to `range_max` (sensor-blind fault, not a physical obstacle) |
| 5 | sudden_impact | robot rammed into a spawned wall at speed, then the wall is removed |

## How the data was generated

1. Gazebo hospital world + Jackal spawn (`clearpath_gz robot_spawn.launch.py`), `forward_navigator.py` drives with simple reactive obstacle avoidance.
2. Three relay nodes (`imu_drift_relay.py`, `lidar_blockage_relay.py`, `odom_slip_relay.py`) subscribe to the real topic and republish on a dedicated `*_view` topic, passing data through unmodified except when a `/anomaly/*/active` trigger is on. `run_anomaly_test.sh` drives two full cycles (baseline → IMU_DRIFT → LIDAR_BLOCKAGE → SUDDEN_IMPACT → WHEEL_SLIP) while `ros2 bag record` captures the `*_view` topics + `/joint_states`.
3. `label_real_anomalies_v4.py` converts the bag to CSV (`extract_csv_4topics.py`) and labels rows using the **actual wall-clock event timestamps** logged during the run (aligned to the bag's real start time), not fixed offline guesses — see Verification.
4. `build_training_dataset.py` merges verified runs; `split_train_test.py` does the cycle-based split.

## Train/test split method

Split **by cycle, not by random row shuffle** — adjacent 20Hz rows inside
one anomaly event are near-duplicates, so a random split would leak and
overstate test performance. Each run has 2 identical cycles; cycle 1
(both runs) → train, cycle 2 + tail baseline (both runs) → test. The
cutoff per run is the midpoint between cycle 1's last event end and
cycle 2's first event start, so no event window is split across the
train/test boundary.

## Verification

Both source runs were checked against raw bag messages (not just the
labelled CSV) to confirm each label actually corresponds to a real
signal change — e.g. LIDAR_BLOCKAGE rows hit exactly `range_max`,
WHEEL_SLIP rows show odom vx/vy near 0 while wheel joints keep moving,
IMU_DRIFT rows show a clear std increase, SUDDEN_IMPACT rows contain
the acceleration spike. Two earlier "real anomaly" recordings
(`anomaly_live_20260819_181740`, `_20260817_190751`, `_20260817_193819`)
were found to have 2–3 of the 4 fault types **not actually injected**
(relay processes weren't running / topic name bugs / trigger timing
drift) and were deleted rather than kept as bad data — do not resurrect
them without re-verifying.

## Known caveats

- `training_dataset_v1_test.csv`, run `20260819_190401`, `timestamp≈358s`,
  `label=0`: one isolated row with `imu` acceleration magnitude ≈100 m/s²
  (baseline elsewhere ≈9.8). Likely a real unintentional bump during
  unattended tail-baseline driving (`forward_navigator.py`'s obstacle
  avoidance is simple reactive, not guaranteed collision-free) — not a
  labeling bug, just a single-row outlier worth knowing about.
- `sudden_impact` windows are shorter (~11s) than the other 3 fault
  types (~15–19s) — it's timed from the trigger script's own start/end
  log lines, which bound the ram+removal sequence tightly.
- Label distribution is imbalanced (normal ≈67%, other 4 classes 5.5–10%
  each) — consider class weighting if training a classifier directly.

## Reproducing / extending

- `extract_csv_4topics.py` — bag → 21-col CSV (topic names are module-level
  constants, override for a different bag's topic layout)
- `label_real_anomalies_v4.py <bag_name> [log_path]` — labels a bag using
  its own `last_run.log`-style event log, not hardcoded offsets
- `build_training_dataset.py` — merge verified `*_labelled.csv` runs (edit
  the `RUNS` list to add more once verified)
- `split_train_test.py` — cycle-based train/test split
- To record a new run: `~/hospital/anomaly_live/run_anomaly_test.sh`
  (requires the hospital world + robot spawn + `forward_navigator.py`
  already running — see chat history / ask for the exact launch sequence,
  it has a couple of known gotchas: a `/clock` bridge that isn't started
  by the launch files, and stale ROS2 node processes from prior runs that
  must be fully killed first or CycloneDDS runs out of participant slots)
