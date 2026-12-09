# OBot-2 reconciled baseline: implementation plan

Starting point: `reconcile/obot2-deployment` at
`ae1c73c59a892137cf905f6c238dc690ff8093ba`. The robot snapshot was copied by
the operator to ros-24 and its checksums and manifest hash verified. This is
the original implementation plan; subsequent results and acceptance are
recorded below.

Goal: reproduce the deployed robot from version-controlled sources and
explicit robot-specific configuration without changing behavior or operational
parameters. The laptop branch is not assumed authoritative over tested robot
behavior. Compare the snapshot and current effective deployment before any
implementation; identify drift and preserve local changes. Keep OBot-1 and
development/simulation behavior intact.

## Proposed file-level work

| Area and files | Proposed reconciliation | Verification and constraints |
|---|---|---|
| Bringup: `src/obot_bringup/launch/obot_base.launch.py`, `obot_cameras.launch.py`, `obot_lidar.launch.py`, `src/obot_bringup/config/path_recorder.yaml`, `src/obot_bringup/package.xml` | Integrate the robot's base launch behavior as an explicit OBot-2 profile: state publisher, controllers, camera and LiDAR includes, OBot-2 mux, valve server and path recorder. Retain the development/OBot-1 selection separately; reconcile package dependencies without guessing license metadata. | Compare resolved launch graph, arguments, topics, remappings and parameter files against the deployed robot. Confirm camera and LiDAR launch files and external dependencies match the deployed versions; do not change defaults for other robots. |
| Mux: `src/obot_bringup/config/twist_mux_obot2.yaml`, `twist_mux.yaml`, launch selection | Make the OBot-2 profile match the robot: joystick `/cmd_vel_teleop` priority 100, test `/cmd_vel_test` priority 90, navigation `/cmd_vel_nav` priority 10, each timeout 0.5 s; no watchdog input or lock. Preserve the generic mux separately. | Compare the entire effective robot YAML, not only these entries, and verify output remapping. The watchdog does not publish `/watchdog_lock`; adding the laptop's fail-closed lock would block motion. No interlock redesign is included. |
| Calibration: `src/obot_description/config/obot_controllers.yaml`, base launch and potentially a separate OBot-2 controller YAML | Preserve deployed separation `0.486`, radius `0.0854`, separation multiplier `0.961`, and left/right radius multipliers `-1.0`/`1.0`, along with the remaining robot controller parameters. Separate robot-specific calibration from any generic defaults as needed. | Compare every effective controller parameter and URDF to the snapshot; confirm OBot-1 behavior is unchanged. No recalibration or tuning. |
| Valve: `src/obot_valve_controller/config/valve_controller.yaml`, `launch/valve_server.launch.py`, `launch/ps4_valve_client.launch.py`, `obot_valve_controller/ps4_valve_client.py`, server/client modules and tests | Preserve the robot server configuration: circle 4 s, square 2 s, triangle 0 s, GPIO `/dev/gpiochip4` pin 22, active-high, and triangle button `-1`. Retain the tested server and existing client behavior; do not enable a new mode or duration behavior as a consequence of reconciliation. | Compare all parameters and client launch defaults. The robot's checkout client and laptop client differ and the inspected deployment did not establish that the PS4 client was running. Retain both changes as candidates until compatibility and intended robot behavior are reviewed; do not silently select the laptop defaults. |
| Interface: `src/obot_valve_interfaces/action/SprayValve.action`, `msg/ValveCompletion.msg`, `CMakeLists.txt`, `package.xml`; `src/obot_msgs/srv/ClickDrive.srv` | Use the newer `duration_sec` action definition already in the robot's separate workspace source and installed share as the tracked authority. Compare all interface package files and the ClickDrive service with the deployed sources and generated outputs. | Remove the duplicate authoritative source only as part of an approved deployment. Verify generated C/C++/Python type support and action/service compatibility for every client and server; a matching text definition alone is insufficient. |
| Units: `systemd/obot.service`, `systemd/obot2-watchdog.service`, `systemd/obot-clickdrive.service`; proposed tracked drop-in templates and CAN unit | Version a reviewable representation of the effective robot units and drop-ins captured in `inventory.txt`, including `can0.service` dependencies, bringup 15 s delay, ROS domain 5, CycloneDDS path, and ClickDrive `max_viewer_linear_speed:=1.0`. Preserve the watchdog's effective unit and ordering. Represent machine-specific paths/DDS separately rather than copying the robot's host file into Git. | Compare `systemctl cat` and `systemctl show` against captured effective units, including all overrides, environment, dependencies and start commands. Preserve the deployed CAN unit's bitrate and restart settings exactly; do not deploy, reload or restart units during implementation. |
| External repositories: `patches/ros_odrive_vel_ramp.patch`, `patches/ros_odrive_jazzy.patch`, `patches/sllidar_a2m12_launch.patch`, `README.md`; proposed pinned dependency manifest | Pin robot `ros_odrive` at `efe8f775f1c1ef1aec4dd23f6f8b2ccdd5239652` with its local velocity-ramp modification; pin `sllidar_ros2` at `34300099fadfc772965962dec837bf436706188f` with its staged launch rename. Existing ramp and rename patches describe those changes; verify application and resulting source trees in disposable clones. Check whether the Jazzy patch applies to this exact upstream revision before declaring it required. | Compare commits, dirty and staged diffs, full source trees and built plugin provenance to the snapshot. Do not alter the robot's external repositories or infer that source proves the running binary. Pin other dependencies only after their provenance is established. |
| Workspace/build: `README.md`, package manifests, proposed deployment manifest/instructions | Define the six `obot-robot/src` package links currently in `~/obot_ws/src` (`obot`, `obot_bringup`, `obot_description`, `obot_msgs`, `obot_valve_controller`, `obot_watchdog`), plus the two external repositories. Replace the separately sourced `obot_valve_interfaces` with the reconciled tracked package only in a future controlled deployment, avoiding duplicate ROS package discovery. Record ROS Jazzy, dependency versions, build order and installed artifacts. | In a clean isolated workspace, build interfaces before their dependent valve/motion packages and rebuild all affected dependents when interface definitions change; derive the complete package selection and dependency graph rather than assuming a partial build is sufficient. Verify install/symlink targets, package resolution and type support. No robot build is authorized now. |
| Watchdog and documentation: `src/obot_watchdog/`, `doc/` | Preserve the deployed corrected core, YAML mask `134218496`, limits, timing and mux independence; retain the broader laptop tests and corrected policy documentation. | Compare source/configuration and installed effective parameters. Intermittent left `Get_Error`/`NO_DATA` remains a separate unresolved issue; do not adjust timeouts, CAN timing or recovery policy. |

## Sequencing and acceptance gates

1. Inspect the verified off-host snapshot in an isolated directory. Record any
   missing provenance identified by the restoration instructions; do not
   change the robot.
2. Implement the proposed file-level baseline in the reconciliation branch
   only after review. Keep changes grouped and inspectable; do not import
   backup files, machine secrets or unrelated untracked work.
3. Compare the resulting OBot-2 configuration and dependency patches against
   captured robot sources and effective unit definitions. Run targeted tests
   followed by applicable package suites and an isolated clean workspace build.
   Confirm OBot-1/development profiles and generated interfaces separately.
4. Prepare an exact deployment manifest, dependency and version inventory,
   backups, rollback plan and source/install hash checks. Resolve differences
   and obtain operator approval before any robot build, configuration change,
   service reload/restart or physical test. Verify stationary/E-stop conditions
   as appropriate; no intentional fault or motion is authorized by this plan.
5. After any separately authorized deployment, compare effective parameters,
   units, controller/CAN health, bus voltage, watchdog diagnostics, interfaces,
   camera/LiDAR and valve availability. Treat intermittent `NO_DATA` as an
   independent open issue rather than evidence of acceptance.

## Candidate implementation and validation, December 8

The reconciliation branch now contains an OBot-2 launch profile and
robot-specific controller, mux and valve configuration. The candidate unit
templates match the captured robot units and drop-ins except that bringup
selects the new OBot-2 launch profile. The generic launch and calibration
defaults are retained. The captured external dependency commits are pinned
in `obot2-external.repos`; their velocity-ramp and LiDAR rename diffs exactly
match the existing patches. The separate Jazzy patch was not present in the
captured robot source and was not applied.

An isolated workspace built 11 packages using the candidate source and copies
of the captured external repositories. The ODrive and LiDAR builds produced
compiler warnings. In separate runs using a localhost-only CycloneDDS domain,
**179 tests passed**: seven hardware-free launch/profile and systemd
configuration tests, 30 watchdog tests, 40 valve tests, and 102 focused motion
and path-recorder tests. The generated `SprayValve` and
`ClickDrive` Python type support loaded, and the action definition matched
the captured separate workspace source. Reconstructing the pinned external
sources with the documented patches reproduced the captured source trees.
These checks do not prove compatibility with currently running robot or laptop
processes, nor do they constitute hardware or deployment acceptance.

An initial combined test invocation reported a valve action-discovery timeout
and unrelated existing lint failures because package lint tests were invoked
from the repository root and scanned the entire tree, including unrelated
existing and generated files. The combined run reported three failures, 176
passes and one skip; it is not counted as a clean run. The valve suite passed
when run separately; the isolated action test also passed alone. These
observations do not establish the timeout's cause. Targeted `ament_flake8`
passed for the new launch files and profile test; repository-wide lint was
not made clean and is not claimed to pass. No robot hardware test, deployment,
rebuild, service restart or restore test was performed.

Before any deployment, review the changed bringup entry point, effective
units and machine-specific DDS file; establish OS/ROS dependency and firmware
versions and binary provenance; and validate end-to-end action type
compatibility. The development PS4 client includes duration-override support
not present in the captured robot checkout's client. Its OBot-2 profile
preserves the disabled triangle mapping and default server duration, but
operator approval and compatibility testing are needed before replacing any
deployed client. Intermittent `NO_DATA` remains unresolved.

The staged deployment and rollback proposal is in
[OBot2_Staged_Deployment_and_Rollback_Plan.md](OBot2_Staged_Deployment_and_Rollback_Plan.md).
This development checkpoint does not authorize deployment.

## Persistent workspace reconstruction, December 8

`/home/ros/Workspaces/obot2_reconciliation_ws` is a new, persistent workspace
with a separate detached `obot-robot` checkout at
`05aa2f463d08e886d87064b21f5ebb4c670299c0`, pinned upstream checkouts and
fresh build/install directories. The checkout differs from the original
`f78a2820af937f37646b4abd7761c83d1856a3d7` candidate only in documentation.
Both external source trees matched the captured robot copies after applying the
documented patches. `colcon list` discovered 11 packages, including one
`obot_valve_interfaces`.

The clean build completed 11 packages in 82.22 seconds; the earlier isolated
build took approximately 107 seconds for the same package count. Both emitted
ODrive and LiDAR compiler warnings. Timing is environment-dependent and does
not establish a performance improvement.

With ROS domain 222, localhost-only discovery and CycloneDDS, the separate
hardware-free runs passed 37 profile/watchdog tests, 40 valve tests, and 102
motion/path-recorder tests: **179 passed**. The first motion run passed 93
and skipped nine viewer tests because the separate viewer source was not
found in this workspace. With `OBOT_VIEWER_SOURCE` explicitly set to
`/home/ros/Workspaces/obot_ws/src/obot/obot`, the rerun passed all 102.
That external viewer checkout was at `b0845be8f52b671f9f41e53772c9b99080050a51`;
its `dual_compressed_viewer.py` had no Git-tracked local modification and
SHA-256 `8acd847442a7f84abd833dec30b6c48adb4d60df8c77be361c42eb8d7cb103a8`.
The viewer source is an additional validation input, not part of the pinned
robot candidate. The earlier 179-test result found it through the old
workspace layout. Generated action/service Python type support loaded, and
targeted lint passed for the same three new files as before.

The workspace is not an immutable release artifact: its source checkouts and
symlink-install targets may be edited later. Recheck revisions, patches and
build inputs before reusing its results. This validation does not authorize
robot-side changes or establish hardware acceptance.

## Robot Gate 1 and Gate 2, December 8

The operator accepted these results as preparation, not deployment approval.
The read-only inventory matched the December 8 snapshot for the inspected
source, service and DDS files. Clocks were synchronized; the best bounded
sample was robot minus laptop approximately -2.13 ms +/- 1.92 ms. During
five stationary minutes, 300 watchdog health messages were received: 293
`NORMAL` and seven `NO_DATA` (2.33% of received messages), six observed
transitions into `NO_DATA`, runs of approximately one to two seconds, and zero
estimated missing messages. This is an observational baseline, not a fix.
Historical Raspberry Pi flags `0x50000` were reviewed by the operator and
remain a separate hardware investigation; current-condition bits were clear.

On the robot, candidate `f78a2820af937f37646b4abd7761c83d1856a3d7`,
`ros_odrive` `efe8f775f1c1ef1aec4dd23f6f8b2ccdd5239652`, and
`sllidar_ros2` `34300099fadfc772965962dec837bf436706188f` were prepared
side by side with the documented external patches. Eleven packages built in
155.98 s with two colcon workers, single-job internal compilation and
reduced scheduling priority. The monitored 75 samples had 51.25-58.95 C
temperature, 42-85.5% CPU, at least 6304.8 MiB available memory, active
operational services, healthy CAN and `0x50000` throttling flags with current
bits clear. Sampled watchdog health was `NORMAL`; sampling cannot rule out
brief `NO_DATA` events between samples.

In isolated domain 222 with localhost-only discovery, separate runs passed
37 profile/watchdog, 40 valve and 93 motion tests, with nine viewer tests
skipped: 170 passed, nine skipped. The laptop passed all 179 with the
separate viewer source explicitly supplied. Three targeted lint files passed;
the earlier combined action-discovery timeout and repository-wide lint
limitations described above remain relevant. No cross-host compatibility or
hardware acceptance follows from these results.

The persistent laptop records are in
`/home/ros/Workspaces/obot2_reconciliation_ws/observations/`. The robot
monitor, build output and provenance were copied there and their SHA-256
hashes matched the robot originals: respectively `c16b2cd3336f15bd201b5d2589752c382b2c3a259b57d9f1f7c234f55e8a1c01`,
`1bfca1d30d9625b1651f9b789c81337d9e0f7adabe8a23795a65de8dafbf603a`,
and `ec8b4f89bd6d9ccf389e323b8cebe1bd0d239ad54aa96945146454b233e371c0`.
The original robot test command and terminal output were recovered from the
session event log in `robot-gate2-test-transcript-20261208.txt`, SHA-256
`e114311e7eae1adbf3326ef74339afe9cc4a421349787cc1c478c452cc165213`.
The original pytest invocation did not save per-test XML.

All four operational services remained active during preparation; no
candidate build/test or monitor processes remained on the final check. The
original workspace and service configuration were not switched. Further
checks and separate approval are required before any switch; see the
[Gate 3 proposal](OBot2_Gate3_Deployment_Proposal.md).

## Final deployment acceptance, December 8

After separately authorized deployment and accepted Gate 4 passive
verification, the operator reported that manual driving using viewer
controls, click-to-drive, spacebar stop and spray valve operation appeared to
operate properly, with no apparent regressions. Spray valve cancellation was
tested successfully; the PS4 joystick and its deadman function were not
tested. The operator accepted the candidate as the new
OBot-2 operational baseline for continued development and supervised
operation. The reported scope does not establish that all checklist items or
individual substeps were tested; see the
[deployment results](OBot2_Deployment_Results_2026-12-08.md) and
[functional acceptance checklist](OBot2_Functional_Acceptance_Checklist.md).

The candidate workspace remains selected through reversible service
drop-ins. The original workspace, deployment backups and separately
authorized rollback capability are to be preserved. Intermittent `NO_DATA`,
the isolated controller overrun, historical Pi power flags, differing
compiled binary hashes and incomplete ODrive firmware/configuration
provenance remain recorded observations; acceptance does not resolve them.
The reconciliation and deployment assignment is complete.
