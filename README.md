# III-Drone-Core

`iii_drone_core` is the main runtime library package for the III system. It holds the shared math/types layer, ROS message adapters, control-domain data structures, and perception/control utilities that other III packages build on.

## Package Role

This package provides:

- strongly typed math, pose, transform, and timestamp helpers
- adapters between internal domain models and `iii_drone_interfaces` ROS messages
- control-side domain objects such as `State`, `Reference`, and `ReferenceTrajectory`
- perception-side representations for point clouds, lines, powerlines, and target transforms
- reusable logic that higher-level packages use for mission execution, supervision, simulation, and ground control

## Directory Layout

### `src/utils`

- `math.cpp`: quaternion, Euler-angle, transform-matrix, projection, and vector math helpers
- `types.cpp`: conversions between Eigen-like internal types and ROS geometry/message types
- `timestamp.cpp`: timestamp wrapper utilities used by time-stamped domain models

These files define the lowest-level primitives in the package. If a module needs positions, orientations, transforms, or conversion between ROS messages and internal representations, it usually depends on this layer.

### `src/control`

- `state.cpp`: the current drone state model
- `reference.cpp`: a time-stamped reference state used by controllers and mission logic
- `reference_trajectory.cpp`: ordered reference sequences for controllers and planners
- `trajectory_generator_client.cpp`: client-side integration with trajectory generation services
- `trajectory_interpolator.cpp`: interpolation utilities for reference trajectories
- `combined_drone_awareness_handler.cpp`: combines state, target, and awareness data into a controller-facing view

This layer is the bridge between perception/system status and the motion-control side of the stack.

### `src/adapters`

- `state_adapter.cpp`: converts `State` objects to and from ROS messages
- `reference_adapter.cpp`: converts `Reference` objects to and from ROS messages
- `reference_trajectory_adapter.cpp`: converts reference trajectory collections to and from ROS messages/path messages
- `projection_plane_adapter.cpp`: serializes projection-plane representations
- `target_adapter.cpp`: serializes target identity and target-transform information
- `point_cloud_adapter.cpp`: converts point cloud data between ROS and internal structures
- `single_line_adapter.cpp`: converts a single detected line representation
- `powerline_adapter.cpp`: converts grouped powerline detections
- `maneuver_adapter.cpp`: serializes maneuver requests/status objects
- `combined_drone_awareness_adapter.cpp`: serializes aggregated awareness data
- `gripper_status_adapter.cpp`: serializes payload/gripper state

Adapters isolate ROS interface details from the rest of the core logic. Most higher-level packages should prefer going through these adapters instead of constructing interface messages manually.

### `src/perception`

- `single_line.cpp`: single-line geometric representation and helpers
- `powerline.cpp`: grouped powerline representation and update logic
- `powerline_direction.cpp`: powerline direction estimation logic
- `hough_transformer.cpp`: Hough-transform based perception support

This code owns the geometric models consumed by maneuvering and awareness logic. It is intentionally close to the math/type layer because it relies on the same transform and quaternion utilities.

### `iii_drone_core/utils`

- `math.py`: Python equivalents of common quaternion and transform helpers used by Python tools and the GUI

This is a narrow Python helper surface, mainly intended for the GC/UI side.

## Key Concepts

### Internal Types vs ROS Messages

The package distinguishes between:

- internal domain objects: compact control/perception models used by algorithms
- ROS messages: transport-oriented representations defined in `iii_drone_interfaces`

The adapter layer exists specifically to keep those two concerns separate.

### Transform-Centric Data Flow

Most perception and target-related modules pass data around as transform matrices, quaternions, and fixed-frame references. That makes frame handling explicit and keeps conversions centralized in the utils/adapters layers.

### Shared Control Vocabulary

`State`, `Reference`, and `ReferenceTrajectory` are the common language used by controllers, mission logic, and parts of the CLI/GC stack. If you need to understand how the rest of the system reasons about motion, start there.

The trajectory generator interpolates: FlyToPosition and FlyToObject use the jerk-bounded interpolator (`/control/trajectory_interpolator/*`), CableTakeoff uses a single fixed-target, jerk-bounded quintic on every profile, and cable-aware flights use the A* + LLS planner. Cable landing never uses the generator: it always runs the line PID (`cable_landing_line_pid_*`). FlyToPosition's straight line (and a waypoint path's entry leg) is refused at goal admission when it crosses a conductor of the stored powerline overview closer than `straight_path_min_cable_distance_m` (the straight-path conductor guard; the workspace's `docs/maneuver-action-lifecycle-contract.md`); `cable_aware_fly_to_position` plans around the conductors instead. The cable-aware planner and the validation of its own trajectory measure every straight piece by its exact closest approach to each conductor (`include/iii_drone_core/control/cable_clearance.hpp`): the planner plans 1 mm beyond `cable_aware_clearance_m`, the validation allows 0.1 mm of single-precision rounding, and a cable-aware target must lie the clearance plus the arrival tolerance plus 1 mm from every conductor so that the terminal hold can hold it (the workspace's `docs/maneuver-action-lifecycle-contract.md`, Cable-Aware Planner Clearance). A cable-aware fly-to holds a fixed anchor (the predecessor's rest command, or where planning began, at rest) while the trajectory generator plans, and the plan starts at the anchor, so a goal is planned once however long the plan takes; `cable_aware_planning_time_limit_s` (5 s) bounds a plan, which then fails with its duration. The path never descends below the ground estimate plus `minimum_target_altitude`. The ground estimate is where the vehicle last rested disarmed on the ground (`include/iii_drone_core/control/ground_altitude_estimator.hpp`): never a rest on the cable, and after a flight never a rest more than `ground_estimate_max_rise_m` (1.0 m) above it, which is a conductor, a pylon or a structure; every minimum-altitude refusal names the estimate's source and age (the workspace's `docs/maneuver-action-lifecycle-contract.md`, Ground Estimate). The planner is compiled at `-O2` in Debug builds (`III_DRONE_OPTIMIZE_CONTROL_KERNELS`; the recorded worst case plans in 0.013 s on a workstation core, about 0.04 s on the Pi 5, instead of 2.9 s and about 10 s), and the start line logs each plan's summary (path, A* expansions, grid, length, time; the same document, Cable-Aware Planning Start-Up). While FlyToPosition, CableAwareFlyToPosition, FollowWaypointPath, FlyToObject or HoverByObject fly, the in-transit following-error guard fails the maneuver when the vehicle stays more than `transit_following_error_limit_m` (2.5 m) behind its reference for `transit_following_error_duration_s` (2.0 s), for example held by an obstacle the overview does not show; the vehicle then holds where it is ("Transit Following Error" in the same document).

## OptiTrack Profile (`opti_track`)

The SDU OptiTrack lab has no cable, so `opti_track` is a reduced flight-basics profile. A node's runtime profile is its `iii_runtime_profile` parameter if non-empty, else `III_SYSTEM_PROFILE` (set by Supervision); an empty or unknown profile is unrestricted.

### Maneuvers

Under `opti_track` the maneuver controller serves only `hover`, `fly_to_position` and `follow_waypoint_path` (an allowlist in `ManeuverAvailableInProfile()`). The other action servers stay up and reject every goal immediately with the ERROR `Maneuver <name> is not available in the opti_track profile`.

### Pose Relay (`opti_track_pose_relay`)

```bash
III_OPTI_TRACK_RIGID_BODY_ID=<id> ros2 run iii_drone_core opti_track_pose_relay
```

The relay feeds the motion-capture pose of one rigid body to PX4's EKF2 as external vision, but only with a valid body-alignment calibration of that rigid body from its calibration file. Core keeps taking its pose from PX4 odometry, never from the motion-capture topic. In the `opti_track` profile it is a boot-level entity of the system daemon (III-Drone-Supervision); it uses no III managed parameters.

- Lab side: a second rclcpp context in the lab's ROS domain subscribes `/body_splitter/body_<rigid_body_id>/pose` (`geometry_msgs/PoseStamped` from the lab gateway Pi; best effort, volatile, keep last 1). Discovery uses the process's DDS settings, so the gateway must be reachable on the lab Wi-Fi (e.g. `ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET`).
- Stack side (the process's own domain): `px4_msgs/VehicleOdometry` on `/fmu/in/vehicle_visual_odometry` (best effort), health on `/opti_track/pose_relay/health`, the readiness heartbeat on `/opti_track/pose_relay/fresh`, the origin command on `/fmu/in/vehicle_command`.

Frames: the lab world is assumed Z up and bodies forward-left-up. Both are rotated by 180 degrees about x into NED/FRD: position `(x, -y, -z)`, quaternion `(w, x, -y, -z)` normalised, `pose_frame` NED. Lab +x becomes north and EKF2 takes the vision yaw as heading. The body orientation is then rotated by the body alignment (below): `q_out = q_ned_from_body ⊗ conj(q_fc_from_body)`, where `q_fc_from_body` is the calibration file's Z-Y-X rotation `body_alignment_yaw_deg`, `_pitch_deg`, `_roll_deg` from the rigid body's (converted) axes to the flight controller's FRD axes; a rigid body whose x axis points 90 degrees right of the nose has yaw 90. **Verify this at the lab before the first flight**: with the vehicle on the floor, PX4's `/fmu/out/vehicle_odometry` must show north increasing when it is moved along lab +x, east increasing along lab -y, down decreasing when it is lifted, and yaw near 0 when its nose points along lab +x (+90 degrees towards lab -y). A Y-up stream or another body convention needs a different conversion.

Each pose is converted on arrival and forwarded at once (no buffering): on average at most `output_rate_hz`, never within half a period of the previous one, and never once it is older than `stale_timeout_s`. After a gap the stream resumes with the first fresh pose, without a catch-up burst. Non-finite poses and quaternions whose norm is not within 0.1 of 1 are rejected and counted. Velocity is unknown (`VELOCITY_FRAME_UNKNOWN`, NaN velocity, angular velocity and velocity variance), quality is 0, the reset counter is incremented each time a loaded calibration changes the body alignment (the first one at start included) so EKF2 resets its heading, and `timestamp` = `timestamp_sample` = the arrival time (system clock, us). With `UXRCE_DDS_SYNCT=0` PX4 replaces both with its own arrival time; `EKF2_EV_DELAY` covers the latency of the chain.

EKF global origin (needs no calibration: a fixed latitude and longitude, sent only while EKF2 intends to fuse vision position, which it never does while an uncalibrated relay sends nothing): Core's awareness handler accepts PX4 local position only with a global origin (`xy_global`, `z_global`). While `send_origin` is set and PX4 is disarmed, has no origin (`vehicle_local_position.xy_global` false) and EKF2 intends to fuse vision position (`estimator_status_flags.cs_ev_pos`), each known from a sample at most 3 s old, the relay sends `VEHICLE_CMD_SET_GPS_GLOBAL_ORIGIN` (param5 latitude, param6 longitude, param7 altitude 0 m) at most every 5 s. The altitude is always 0: PX4 1.16 fuses vision height as an absolute altitude (it resets its altitude to the vision -z and compares the vision z with the global altitude), so PX4's local z equals the lab height only with an origin at 0 m, and any other origin altitude moves every PX4 height by that amount. For the same reason the relay also re-sends the origin, under the same conditions, when PX4 reports an origin (`xy_global`, `z_global`) whose `ref_alt` is not 0 (within 0.01 m), which corrects an origin set by an older relay or another tool. It never sends while armed or while PX4 reports an origin at 0 m, and keeps evaluating for as long as it runs, so PX4 and its agent may come up after the relay.

Settings: host settings from the environment (`ReadPoseRelayConfiguration`), read once at startup; on the aircraft `/etc/iii/opti_track.env`, which the system daemon's unit reads. An unset rigid-body ID or a value that does not parse or is out of range does not end the process, since a supervised restart would only repeat it: the relay logs the error once, publishes ERROR health naming every invalid variable, and has no lab side, odometry, heartbeat or origin command.

| Variable | Type | Default | Valid |
| --- | --- | --- | --- |
| `III_OPTI_TRACK_RIGID_BODY_ID` | int | unset | >= 0, the Motive rigid-body ID |
| `III_OPTI_TRACK_LAB_ROS_DOMAIN_ID` | int | 0 | [0, 232] |
| `III_OPTI_TRACK_OUTPUT_RATE_HZ` | number | 50 | [1, 200] |
| `III_OPTI_TRACK_STALE_TIMEOUT_S` | number | 0.15 | (0, 1] |
| `III_OPTI_TRACK_POSITION_VARIANCE_M2` | number | 0.0001 | (0, 1] |
| `III_OPTI_TRACK_ORIENTATION_VARIANCE_RAD2` | number | 0.0004 | (0, 1] |
| `III_OPTI_TRACK_SEND_ORIGIN` | true/false (1/0, yes/no) | true | |
| `III_OPTI_TRACK_ORIGIN_LATITUDE_DEG` | number | 55.3672 | [-90, 90] |
| `III_OPTI_TRACK_ORIGIN_LONGITUDE_DEG` | number | 10.4310 | [-180, 180] |
| `III_OPTI_TRACK_CALIBRATION_FILE` | path | `$CONFIG_BASE_DIR/opti_track/calibration.yaml` (`CONFIG_BASE_DIR` defaults to `$HOME/.config`) | absolute |

Calibration file (`utils/opti_track_calibration_file.hpp`): a flat YAML mapping, one `key: value` per line, with `schema: iii.opti-track-calibration/v1`, `rigid_body_id`, `body_alignment_roll_deg` [-180, 180], `_pitch_deg` [-90, 90] and `_yaw_deg` [-180, 180], and metadata (`calibrated_at`, `source`, `session_id`, `residual_deg`, `uncertainty_deg`, `delay_ms`, ...). The Runtime API is its only writer (atomically, keeping the previous valid file as `<file>.bak`); the relay reads it at start and on `/opti_track/pose_relay/calibration/reload` (`std_srvs/Trigger`, refused while armed), never otherwise. The forwarding rule: the relay forwards nothing to PX4 unless the file holds a valid calibration of its rigid body. No file, an unreadable or invalid file, and another rigid body's calibration are "not calibrated" with that reason; only an unreadable or invalid file falls back to a valid `.bak` of the same rigid body (a removed file is a withdrawn calibration). The poses are still received without a calibration, so the calibration below can run.

Readiness (`std_msgs/Header` on `/opti_track/pose_relay/fresh`, `frame_id` `opti_track_pose_relay`, stamped now): 2 Hz while a pose was forwarded within `stale_timeout_s`, nothing otherwise. Supervision keys the relay's readiness on it rather than on the odometry stream.

Health (`diagnostic_msgs/DiagnosticStatus` named `opti_track_pose_relay`, always 2 Hz): ERROR for invalid settings, without a calibration (message `not calibrated: <reason>; pose stream: <stream health>`), before the first pose, or when the last one is older than `stale_timeout_s`; WARN when, during the last period, the stream had a longer gap, its rate was below half `output_rate_hz`, or poses were rejected; OK otherwise. While it forwards the message is `forwarding: <stream health>`. Values: `input_rate_hz`, `output_rate_hz`, `last_input_age_ms`, `max_input_gap_ms` (since the previous message), `lab_stamp_age_ms` (arrival minus header stamp; informative only, the clocks differ), `stale`, `origin_sent`, `rigid_body_id`, `rejected_samples`, `forwarding`, `calibrated`, `calibration_message`, `calibration_file`, `calibrated_at`, `calibration_source`, `body_alignment_roll_deg`, `body_alignment_pitch_deg`, `body_alignment_yaw_deg` (applied); `nan` where unknown. The system daemon shows its message in `iii system status`.

Body-alignment calibration (opti_track profile; the Runtime API commands `opti_track.calibration.start` / `.cancel`, the GUI Flight page and `iii opti-track calibrate` call these services). `std_srvs/Trigger` services `/opti_track/pose_relay/calibration/start` and `/cancel`. Start is refused with invalid settings, while armed, or without a pose in the last 2 s; it needs no calibration. While collecting, the relay subscribes `/fmu/out/vehicle_angular_velocity` (its PX4 timestamps mapped to the steady clock by the smallest arrival offset) and keeps the raw OptiTrack orientations; once a second it fits, off the executor thread, the rotation between the two (`BodyAlignmentCalibrator` in `utils/opti_track_body_alignment.hpp`): the OptiTrack delay from cross-correlating the rotation-rate magnitudes, then weighted Kabsch over 0.25 s window rotation pairs (OptiTrack relative rotations against gyro-integrated ones) with one outlier refit. It succeeds once at least 720 degrees of rotation are collected, the axis spread (λ2/λ1) is at least 0.15, the residual at most 6 degrees, the uncertainty at most 0.5 degrees and the delay correlation at least 0.7. A session fails after 180 s, and aborts when the vehicle arms or the pose is lost for 2 s; the current calibration then stays. Status: `diagnostic_msgs/DiagnosticStatus` named `opti_track_body_alignment` on `/opti_track/pose_relay/calibration` (reliable, transient local), published on every change and once a second while collecting, with `state` (idle, collecting, succeeded, failed, cancelled), `session_id`, `progress`, `elapsed_s`, `timeout_s`, `hint` (the next hand motion), the fit quality (`rotation_deg`, `axis_spread`, `residual_deg`, `uncertainty_deg`, `lag_ms`, `lag_correlation`, `windows`), `estimate_*`, `result_*` and `applied_*` roll/pitch/yaw (`applied_*` `nan` without a calibration), `result_saved` (the relay loaded this session's result from the file), `rigid_body_id`, `calibration_file`, `calibrated`, `calibration_message`, `calibrated_at` and `calibration_source`. The relay writes no file: the Runtime API saves a successful result (with the session's quality and delay) to the calibration file and calls the reload, and the relay forwards with it at once.

## Tests

The current test suite covers:

- utility math/type conversions and timestamp/history semantics
- control objects such as `Reference` and reference trajectories
- basic and perception adapter serialization paths
- combined-awareness handler behavior
- the opti_track maneuver allowlist and the OptiTrack pose relay (frame conversion, output gate, health, origin decision, an end-to-end relay through both contexts)

Typical package-only commands:

```bash
colcon build --packages-select iii_drone_core
colcon test --packages-select iii_drone_core --ctest-args --output-on-failure
colcon test-result --verbose
```

## How To Extend This Package

- add new message transport only through an adapter, not directly inside control or perception logic
- keep frame and transform conversions centralized in `utils` and adapter helpers
- add tests when changing math or serialization behavior, because downstream packages rely on these semantics heavily
- document new control/perception models in this README when they become part of the shared package surface

## License

MIT, see [LICENSE](LICENSE).
