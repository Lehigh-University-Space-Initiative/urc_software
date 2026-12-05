# DCS 2027 Stage 1 — software and mock feedback only

This opt-in package does not replace a deployed driveline node. It has no CAN
backend, physical controller publisher, or hardware-enable option. Never remap
its mock output into a physical actuator consumer. The simulation package and
legacy driveline/arm paths remain independent.

The existing `RoverDriveCommand2027` message and provisional C++ kinematics header
are unchanged. This standalone package avoids coupling Stage 1 builds to the
main-computer arm/video dependencies. It implements the same nominal skid formula
with radius 0.1080 m and track 0.5013 m; it does not implement traction prediction,
Ackermann steering, gearing, encoder calibration, or motor control.

Build `cross_pkg_messages` first, then `navigation_urc` and `drivetrain_2027_urc`
with BUILD_TESTING=ON for the Stage 1 tests.
Run `ros2 launch drivetrain_2027_urc stage1_mock.launch.py` in an isolated ROS domain.
Run `colcon test --packages-select drivetrain_2027_urc --ctest-args -j1` and inspect
`colcon test-result --verbose`. Existing ten Gazebo regressions remain registered
in rover_sim_urc under its original two opt-in test flags.

## Opt-in waypoint integration

```bash
ros2 launch drivetrain_2027_urc stage1_waypoint_mock.launch.py target_lat:=38.001 target_lon:=-110.0
```

Use an isolated ROS domain. This launch starts the mock arbiter and waypoint
follower. Provide synthetic GPS on `/dcs_stage1/gps_data` and stopped, centered
mock feedback on `/dcs_stage1/mock_feedback`. Stamp both inputs using system
time. The arbiter starts disabled and requires an explicit autonomy request
on `/dcs_stage1/set_mode`.

The follower sends each stamped decision and its GPS fix interval together on
`/dcs_stage1/waypoint_command`. Zero identifies an unusable fix. A new interval
begins after expiry, an invalid fix, or a backward clock jump. Reacquiring GPS
can repeat a fix timestamp. The interval ID still changes, even if the arbiter
missed every intervening zero decision.

Waypoint autonomy requires a fresh healthy decision and stopped, centered mock
feedback. Arrival within the target radius keeps autonomy enabled. During active
autonomy, GPS loss or a changed interval stops wheel requests and latches
`GPS_LOSS`. GPS restoration alone leaves the wheels stopped. Reset the fault,
then explicitly select autonomy with fresh post-disarm evidence. Motion requires
a subsequent command. Follower silence with healthy feedback still latches
`COMMAND_TIMEOUT`. The standalone launch accepts synthetic stamped velocity
commands without a GPS requirement.

Add `with_joystick:=true` to the waypoint launch to start JoyMapper alongside
the follower. Supply system-time-stamped `sensor_msgs/Joy` on
`/dcs_stage1/joy0` and `/dcs_stage1/joy1`. With the default
`swap_joysticks=true`, the drive axis of `joy0` controls both right wheels and
`joy1` controls both left wheels, at -4 rad/s times the respective axis. Both
front steering requests are zero. This is a mock mapping pending validation
with the 2027 steering controls.

JoyMapper checks each Joy sample against its 250 ms input limit and stamps
`/dcs_stage1/manual_command` when it produces the request. Stage 1 separately
checks the manual request's age and requires explicit mode selection. On stick
dropout the mapper sends one zero request, then waits for fresh neutral samples
from both sticks before accepting a new deflection. If silence outlasts the
command lease, or if the mapper stops while MANUAL is active, Stage 1 latches
`COMMAND_TIMEOUT`. Fresh joystick traffic cannot reset that fault or select a mode.

## ROS interface

All paths below are under `/dcs_stage1`:

| Endpoint | Type | Meaning |
|---|---|---|
| manual_command | cross_pkg_messages/RoverDriveCommand2027 | Four wheel rad/s, FL/FR steering joint rad |
| autonomy_cmd_vel | geometry_msgs/TwistStamped | Body-frame linear.x m/s and angular.z rad/s only |
| waypoint_command | cross_pkg_messages/WaypointCommand | Waypoint launch only: stamped velocity and GPS interval ID |
| gps_data | cross_pkg_messages/GPSData | Synthetic, system-time-stamped GPS for the opt-in waypoint follower |
| mock_feedback | sensor_msgs/JointState | Explicitly synthetic four-wheel/two-steering state |
| emergency_stop | std_msgs/Bool | Mock software interlock; true latches a fault |
| set_mode | cross_pkg_messages/SetDriveMode2027 | Request DISABLED=0, MANUAL=1 or AUTONOMY=2 |
| reset_fault | std_srvs/Trigger | Explicit reset; never automatically enables a mode |
| mock_command | cross_pkg_messages/RoverDriveCommand2027 | Software request only; not an actuator output |
| status | std_msgs/String | JSON mode/fault/feedback and invariant physical_outputs_enabled=false |

Feedback requires exactly these names, in any order, with six finite positions
and velocities: `front_left_wheel_joint`, `rear_left_wheel_joint`,
`front_right_wheel_joint`, `rear_right_wheel_joint`,
`front_left_steering_joint`, `front_right_steering_joint`.
Effort is optional; when present it must contain six finite values.
No mock plant or fake calibration is started automatically.

## Policy

- Startup is DISABLED and inputs cannot arm it implicitly.
- Disabling an active mode discards its command and stops wheel requests. A request
  to switch directly between active modes also disables the arbiter and is rejected.
- Selecting a mode requires fresh stopped feedback stamped after the most recent
  disable from an active mode or first fault latch. A stopped sample taken before
  that event cannot qualify even if it is delivered afterward. Repeating DISABLED
  while already disabled preserves the original feedback cutoff.
- AUTONOMY additionally requires both measured steering angles within 0.02 rad of
  zero. A zero steering request does not substitute for centered feedback.
  Loss of centering while active latches a fault.
- Inactive command sources are ignored. Repeated mode requests/output ticks cannot
  refresh a command lease. No cached command survives a mode change.
- All stamped inputs require positive, normalized system-time stamps, empty or
  `base_link` frame ID, age below 0.5 s, and strictly increasing stamps per source.
  Commands must also be newer than mode selection. No coordinate transform is
  performed. Empty frame ID explicitly means body/actuator coordinates here.
- Command and feedback deadlines use monotonic time, checked every 50 ms.
  Delayed messages receive only their remaining 0.5 s age budget.
- While AUTONOMY waits for its first accepted command, a request with a valid
  frame and in-envelope values is discarded if its positive, nonfuture stamp
  is at or before mode selection. This leaves the output, lease, and fault
  state unchanged. The startup watchdog still runs. After the first accepted
  command, stale and out-of-order requests follow the normal fault rules.
- An opt-in MANUAL handoff can also discard such a frame while awaiting its
  first command, provided its stamp is newer than the last accepted MANUAL
  command. Previously accepted or out-of-order stamps still fault. Standalone
  MANUAL uses the strict check by default.
- Selected invalid/stale commands, missing feedback/commands, lost autonomy
  centering and asserted emergency input latch DISABLED. Requests stop wheel
  motion and hold the last bounded mock steering measurement; faults do not
  automatically center steering.
- Clearing emergency input does not reset the latch. Reset requires DISABLED,
  a released emergency input, and fresh stopped feedback stamped after the fault
  latched. Reset leaves the arbiter disabled. A separate mode request and subsequent
  fresh command are then required.
- Unexpected node exceptions are not hidden. Cleanup publishes no final command.

The ±100 degree steering bound is the supplied DCS software limit. The 6 rad/s
wheel cap, 0.05 rad/s stopped tolerance, 0.02 rad centering tolerance and 0.5 s
leases are **mock-test settings**, not approved physical operating limits.

Headers assume synchronized, nonregressing system clocks. This is not source
authentication or protection against forged fresh timestamps. Feedback is not
proof of calibrated hardware. A process hang, false feedback, scheduler failure,
or injected publisher can invalidate these software assurances. The emergency
input is not a physical emergency stop. A future hardware backend needs separate
independent output inhibition and a validated safety/feedback contract.

Stage 1 scope: Stage 1 arbitration and mock verification only. No changes to
CANDriver, MotorManager, SPARK firmware, motor configuration, physical launches,
existing Gazebo controllers, or shutdown supervision are authorized by this package.

## Phase 2 receive-only observer

Run `ros2 run drivetrain_2027_urc can_feedback.py` explicitly on a 64-bit Linux host
with an already configured can0. The observer reads existing broadcasts and publishes
`/drivetrain_2027/can_feedback` independently of all Stage 1 inputs and launch modes.
It never brings up the link, requests status frames, or sends heartbeats or motor commands.

Bus 0 IDs 1–4 report Status 1 motor-shaft RPM in left-front, left-rear, right-front,
right-rear order. IDs 5 and 6 report Status 5 absolute encoder revolutions for left
and right front steering. These layouts assume the pre-2025 SPARK MAX protocol used
by the shared driver. Each signal is missing until observed, fresh below one second,
and stale thereafter. The last valid raw value and its receive age remain visible when
stale. Missing/down interfaces are reported in the interface field. A fresh zero is
a measured reading. This diagnostic threshold does not qualify motion or prove calibration.

The virtual-bus test requires a private Linux network namespace with vcan support
and no existing can0. Its injector and capture cover startup through shutdown.
Verify wiring, firmware, broadcast settings, encoder calibration, and the adapter's
listen-only / acknowledgment behavior separately on the bench.
