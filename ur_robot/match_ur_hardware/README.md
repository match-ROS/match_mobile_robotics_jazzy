# MATCH local multi-UR adapter

Local UR-only bringup for clients such as UWA. Existing algorithms stay in
`mur_control`; readiness stays in `mur_launch_hardware/ur_startup_enable.py`.
Status reuses `match_mur_gui/ur_dashboard_safety_check.py` with `clear=False`.
No SSH/rsync/MiR/lift processes. UWA supplies inventory and its separate UI.

`arms.launch.py inventory:=... arms:=right_rear mode:=mock` starts one manager
per arm with prefixed joints and separate raw TF topics. Real hardware is an
explicit `mode:=hardware`. Launch never powers on, releases brakes or plays a
program, and loads motion controllers inactive. Per-arm ports must differ.
External Control URCaps use the matching script-sender port/current host IP.

Latest user correction, 2026-11-10: removed the additional UWA arm-count,
Dashboard-state/remote/program-path preflight and activation lock. Manual
prepare/play/controller operations go directly to existing UR helpers/services;
UR/driver rejections are reported. The robot network is Ethernet. Prepare never implicitly
plays; explicit play starts the currently loaded program. Profile field
external_control_program is informational only. Technical identity/port checks
and duplicate-driver protection remain.

`ur_operation` supports status, prepare, play, stop, inactive, cartesian,
trajectory, load and joints. Hardware trajectory selects the scaled UR controller.
`joints` only subscribes to JointState and does not inspect Dashboard/program state.
`load` activates broadcasters and loads motion controllers inactive, useful after
an earlier spawner failure without restarting the whole driver.

Existing collision code checks a single other-arm chain and fixed boxes, not a
complete four-arm/table/tool scene. Algorithms and native UR/controller-stop
mechanisms are unchanged; collision remains disabled in the initial UWA profiles.
No real power/brake/play/goals were sent in this implementation.

UWA Cartesian jogging uses `JogTransport` and the same existing plugin/topic.
Its inventory defaults `compliance_enabled` to false: zero admittance and
wrench-twist gain, no FT dependency. `cartesian` reloads the plugin inactive
before activation because its gains are read in `on_init`. MuR defaults remain
unchanged. UWA hardware uses ROS domain66; Mock uses domain67 throughout its
GUI/child processes/launch/transport, separate from Gazebo64 and OAK65.

See [handover](HANDOVER.md) and UWA `docs/ur_control_gui.md` for procedure/evidence.

`trajectory.py` supplies generic single-arm FollowJointTrajectory execution for
UWA parking. It validates six-joint/time/sample fields and uses the native scaled
UR JTC (ordinary JTC for mock), with cancellation/deactivation on interruption,
guard failure or timeout. It never starts a UR program or touches another arm.
Full-cell MoveIt checks and explicit state/model-bound plan artifacts belong to
UWA `park_arm`. See its `docs/hardware_parking.md` for model assumptions and the
separately operator-approved first physical trial; automated tests remain mock.
