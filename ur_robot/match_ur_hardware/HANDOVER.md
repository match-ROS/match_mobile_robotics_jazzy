# Current direct-test behavior, 2026-11-10

Operator-approved first UWA hardware parking test completed: new generic
trajectory.execute_trajectory validates message fields, switches only one arm
to its native scaled JTC, cancels/deactivates on failure and never powers on,
releases brakes, starts a UR program or commands another arm. UWA owns the full
MoveIt path check/artifact/preview and rechecks start states immediately before
motion. Real right_front parked successfully along the operator-reviewed61.81s
path, final joint error3.56e-5rad. right_rear stayed within1.02e-4rad sensor
variation; left states are user-declared Home, not measured. First attempt had
no reverse connection after driver restart and aborted on native path tolerance.
Operator Stop/Play restored all three sockets; exactly the same approved path
then succeeded, no tolerances relaxed. Logs setup/logs/uwa-parking-*, UWA guide
docs/hardware_parking.md. Mock regression and23 targeted tests passed. Front JTC
holds target; rear motion controllers inactive, both driver owners kept open.
Old front manager had published zeros; direct output-only RTDE disproved them,
and replacing only that stale instance restored plausible ROS joint readings.

Latest follow-up: cable replaced, current robot routes use enp87s0 and
PC192.168.8.209. Prior Wi-Fi transport notes below are historical. MuR-style
UWA jog dialog now uses the existing IntegratedCartesianAdmittanceController
and shared MuR direction mapping. Default compliance OFF (both gains zero,
FT/require_wrench false), recreated inactive before explicit activation because
the plugin reads gains in on_init. No changes to C++ controller/collision code.
Hardware domain66 and Mock domain67 are isolated through GUI, child processes,
launch and JogTransport. Mock TF topics are per-arm, not global hardware TF.
19 targeted tests, three-package build and single-arm live mock jog passed:
setup/logs/uwa-jog-{unit,build,live}.*. Real preset readback confirms zero gains,
FT false; native UR RUNNING/NORMAL, program STOPPED, no real commands sent.
User reports External Control still configured with50002; must use54002 for
right_rear. Ethernet ping0.317–0.344ms/no loss, driver listening54002; no50002
listener. Only right_rear driver was restarted after proving program stopped;
right_front retained. See UWA docs/ur_jogging.md for operator procedure.
Final real readback now receives all six finite right_rear JointStates with
program STOPPED (setup/logs/uwa-jog-hardware-joints.json), superseding previous
failed read attempts for that arm. Full four-arm Mock GUI regression on domain67
also passed (uwa-jog-full-gui.log): controller switching/reload,24 names,
log export, STOP, manager-exit recovery and owned teardown.
Broader MuR regression includes one pre-existing MiR test-fixture failure
(QMainWindow lacks modules); targeted Cartesian startup/mapping tests8passed.

Feedback/diagnosis follow-up: user export143545 proves right_rear state-helper
and manager exited with−11 around13:59; launcher41339 kept its arm lock. After
verifying no manager remained, only that orphan was stopped, without Power/Brake/
Play/goals. Future manager exits shut down associated launch/helpers; native
segfault cause remains unknown. Isolated mock test killed one manager, verified
other arm launches remained, restarted the failed arm with lock released, and
cleaned up.17 offline tests/build/live check passed, setup/logs/uwa-feedback-*.
UWA UI now provides persistent high-contrast click/running/success/error feedback.

UI follow-up, same date: own adapter messages translated to English for UWA's
English GUI. No command/state-gate changes. UWA now exports full session/process/
related ROS logs using Save logs; latest completed archive is recorded in
workspace setup/logs/uwa-control/latest-export.txt. For diagnostics inspect that
manifest first. Sixteen offline tests, two-package build and isolated mock GUI
integration including an export during active controllers passed; logs named
setup/logs/uwa-english-log-{tests,build,live}.log. Existing hardware drivers kept.

**Supersedes the preparation/activation gates described in the historical
implementation below.** User explicitly requested removal of our extra safety
checks to test brakes, joint reads and controller switching over Wi-Fi.

Removed: UWA Dashboard NORMAL/remote/RUNNING/PLAYING preflight, exact program
path, inactive-controller prerequisite for prepare, arm-count/active-arm-count
limit and activation lock. GUI can operate existing drivers without owning them;
rqt needs no preactivation gate. Status is informational. Calls still report
native UR/controller errors, and no native safety or collision algorithms were
changed. Prepare/play remain explicit, separate; no automatic protective-stop
recovery. No agent-side real power/brake/play or motion goals.

Added joints (read-only JointState) and load (broadcast/loader recovery) operations.
GUI shows rad/degrees. Existing hardware log proves both broadcaster spawners
failed around13:48/13:49 while controller services/network were unavailable;
RTDE reconnects30004/primary30001 also logged. Native read() obtains actual_q
independently of program runtime. The8-s hardware read returned no samples;
real reception has not yet been demonstrated. Existing hardware drivers were
not restarted/stopped. New GUI attaches instead; old owner window stays open.
Future launch waits indefinitely for manager availability and uses60-s spawner
service timeout. Technical port/profile validation and duplicate-driver locks
remain. Wi-Fi is not blocked.

Current evidence:14 offline tests, two-package build, isolated mock namespace
/uwa_mock_validation; direct one/two/four-arm scaled-controller switching without
Dashboard calls, joint reader, four admittance plugins and GUI STOP/owned teardown.
Workspace logs setup/logs/uwa-direct-{tests,build,live}.log; final JSON under
setup/logs/uwa-control/mock-gui-validation.json. Previous small-system gate tests
are historical and no longer describe the current policy.

## Historical first implementation (superseded gates)

# Local multi-UR adapter, 2026-11-10

User goal: keep UR startup/readiness and custom controllers in MATCH, provide a
small UWA client without SSH/rsync/mobile infrastructure. Implemented as
`match_ur_hardware`; UWA owns inventory, layout and `uwa_cell_control` GUI.

Reused, without algorithm changes:

- `mur_control/src/integrated_cartesian_admittance_controller.cpp`:
  `mur_control/IntegratedCartesianAdmittanceController`, J-PARSE, force bias,
  motion limits and optional capsule/box collision response.
- `mur_launch_hardware/scripts/ur_startup_enable.py`: explicit prepare/play.
  Wrapper disables automatic recovery/retries/program interruption. Prepare
  does not play; play requires an exact configured loaded-program path.
- `match_mur_gui` read-only Dashboard helper (`clear=False`) and local process
  termination fallback. No inheritance from its Qt5/mobile main window.
- Upstream `ur_rsp.launch.py`, UR hardware interface, dashboard client,
  robot_state_helper, controller_stopper and native ROS controllers.

One manager and separate raw TF topics per arm, prefixed joints and validated
nonoverlapping reverse/script/trajectory/command ports. Mock default, five
active broadcasters and four inactive motion controllers. Real driver launch
never powers on, releases brakes or plays programs automatically. Existing
MuR launch defaults are preserved; those are not the UWA entry point.

Important boundary: collision response models one other arm, not the complete
four-arm/table/tool scene. Superseding the initial blanket refusal, the user
explicitly requested one/two-arm activation on 2026-11-10, initially right_rear.
Adapter now counts already active known arms and refuses more than two, with
an interprocess activation lock. External ROS/rqt callers are outside this
adapter gate. Normal remote RUNNING and exact configured program PLAYING are
required before activation; no implicit startup. Hardware trajectories use
scaled_joint_trajectory_controller. Collision remains disabled in the profiles,
including one-arm operation. Hardware startup, wrench response and real collision avoidance
have not been tested by this work. Factory kinematics/program paths remain
unset in the initial UWA inventory; missing IPs are never guessed.

Lyrical build of adapter and UWA package passed. Ten offline tests passed.
GUI/ROS mock integration started all four arms with 24 finite uniquely named
joints, initial motion inactive, activated all four existing admittance plugins,
deactivated them with GUI STOP and cleanly removed owned driver process groups.
Evidence: workspace `setup/logs/uwa-control/mock-gui-validation.json` and
`mock-controller-gui.png`; build log `setup/logs/uwa-control-build.log`.

Initial mock failures fixed: rcl parameters reject YAML aliases, so generated
controller YAML uses a no-alias SafeDumper; parallel spawners require per-arm
ROS_HOME to avoid a global spawner lock. Tests cover the former regression.
No physical driver/power/brake/play/motion commands were executed.

Original domain note (superseded): initially all UWA modes used66/localhost.
Now hardware66/Mock67; simulation64 and camera65 unaffected.
Software stop reports errors, but CLI currently handles arms sequentially and
does not provide a real-time simultaneous stop guarantee. Full procedure and
remaining hardware integration: UWA `docs/ur_control_gui.md`.

Follow-up evidence: 16 offline tests and two-package build passed. Real activation
dispatch checked with stubbed ROS (one/two arms, Cartesian/scaled trajectories).
Live hardware activation branch exercised only against local mock managers,
with Dashboard replaced in-process: one and two arms activated, a third refused;
then ordinary four-arm mock activation/GUI STOP/owned teardown passed again.
Workspace logs `setup/logs/uwa-control-small-system-*`, final JSON above.
