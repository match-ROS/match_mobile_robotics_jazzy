# Shared local UR adapter

- This package stays in the MATCH repository. UWA supplies its inventory and UI;
  controller algorithms remain in `mur_control`, startup in `mur_launch_hardware`.
- No SSH, rsync, MiR, lift, batteries or distributed host preparation here.
- User-facing operation messages are English for the UWA GUI (user request,
  2026-11-10). Diagnostic exports are owned by UWA; newest successful archive
  is listed in workspace setup/logs/uwa-control/latest-export.txt.
- Launch is mock by default, with all motion controllers inactive. Never attach
  automatic power/brake/program/startup calls to driver-launch events.
- Latest user correction on 2026-11-10 removes extra UWA arm-count,
  Dashboard NORMAL/remote/RUNNING/PLAYING, exact-program-path and GUI-ownership
  gates. Commands go directly to existing UR helpers/controller services;
  native UR/driver rejections remain authoritative. No transport-specific gate is added. The robot network is now Ethernet.
- Prepare still does not implicitly play a program or clear protective stops;
  play is an explicit separate operator action for the currently loaded program.
  Do not bypass native UR safety or modify the existing collision algorithms.
- Keep technical identity/port validation and duplicate-driver protection.
  A controller-manager exit must shut down its associated launch/helpers and
  release the launch lock; do not leave an orphaned launcher blocking restart.
  Motion controllers start inactive; automated regressions use mock and send no
  real goals/power/brake/play. A separately operator-approved hardware parking
  trial is explicitly authorized for UWA right_front (2026-11-10); record it as
  hardware evidence, never as an unattended regression or blanket authorization.
- Live mock validation uses /uwa_mock_validation, never /uwa_hardware while
  physical drivers are running. UWA hardware uses domain66, mock uses domain67;
  keep command clients, launch and jog transport on the corresponding domain.
  Preserve those drivers when opening a new GUI.
- Keep controller parameters, namespaces, joint prefixes and reverse ports unique.
  Candidate minimal protection (user redesign request2026-11-24) is opt-in via
  `UWA_PROTECTION_BACKEND=minimal`: preserve both trajectory controller names,
  use `uwa_cell_protection/PausableJointTrajectoryController`, and preload the
  six-joint collision hold inactive. The default backend stays unchanged until
  a separately arranged runtime activation. Software pause preserves retained
  trajectory actions; manual jog/velocity modes require a fresh explicit start.
  Runtime spawners must use the arm namespace as well as the absolute manager
  path: Lyrical selects namespaced controller YAML by the spawner namespace.
  Keep motion controllers inactive when loading them for preparation.
  Do not reuse MuR calibration files for UWA arms or guess missing IPs.
- GUI process termination owns only its own process groups. Never blanket-kill ROS.

- Cartesian compliance defaults OFF for UWA: zero admittance and wrench-twist
  gain, no FT sensor/required-wrench dependency. Recreate this on_init-configured
  plugin inactive before activation to apply changed presets. Preserve MuR
  defaults outside the adapter. Jogging uses the same controller/TwistStamped
  topic, shared Qt-independent MuR direction mapping, and operator hold/release.
