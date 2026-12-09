# OBot-2 staged deployment and rollback plan

Status: **proposal only**. The reconciliation candidate is accepted for a
development checkpoint, not for deployment. No step below authorizes a
robot-side change, build, service restart, motion or induced fault.

The software candidate is `f78a2820af937f37646b4abd7761c83d1856a3d7` on
`reconcile/obot2-deployment`; later documentation-only commits do not change
that candidate. Confirm the exact approved commit and file hashes before
deployment. Do not merge to `main` as part of this plan.

## Gate 1: review and authorize preparation

Before any work on pi-bot-2, the operator reviews the candidate, acceptance
criteria, exact file/parameter changes, dependency versions, client/interface
compatibility and rollback procedure. Obtain explicit approval for each
subsequent stage; approval of preparation is not approval to build, switch,
restart or exercise the robot.

Record a fresh, read-only inventory of:

- Robot checkout, untracked and modified files, external repositories and
  their patches, workspace source links, installed package and binary hashes,
  active launch/configuration, interfaces and generated type support.
- Operating system, ROS and dependency versions, controller firmware and
  configuration, CAN setup, device paths, DDS file, systemd fragments,
  drop-ins, enablement and effective parameters.
- Current service states, controller state and errors, CAN health, watchdog
  state/health and bus-voltage availability. Record existing warnings rather
  than changing their thresholds or policy.

Compare this inventory with the December 8 captured baseline; stop for review
if it has drifted or provenance is incomplete. Preserve all robot-local
modifications, including the independent valve-interface workspace source.
Verify both snapshot copies using the
[restoration instructions](OBot2_Reconciliation_Snapshot_Restoration.md).
The snapshot is incomplete: before switching, take and verify a fresh,
independent backup sufficient to restore the *then-current* source trees,
workspace links and build/install artifacts, service files and drop-ins,
DDS/configuration and other affected state. Test restoration in a safe staging
location. Do not proceed if a viable rollback cannot be demonstrated.

## Gate 2: authorize an isolated robot-side build

Only with explicit operator approval, prepare a separate candidate checkout and
workspace without modifying the current checkout, workspace links, installed
units or running services. Use the approved commit and pinned external
revisions and reviewed patches; ensure exactly one valve-interface package is
discovered. Build the candidate and affected dependents in that separate
workspace. Record build inputs, compiler output, generated interface/type
support and artifact hashes; verify installed package resolution and run
appropriate hardware-free regressions.

Compare the candidate's resolved launch graph, complete effective parameter
sets and unit/drop-in definitions against the fresh robot inventory. Preserve
the current OBot-2 mux, wheel calibration, valve settings, CAN settings,
watchdog mask and policy, DDS settings and ClickDrive speed limit. Resolve
discrepancies by stopping for review, not by silently changing the robot.
Confirm the action/service type support is compatible across robot and laptop
clients. The newer PS4 client's duration-override support differs from the
captured robot-checkout client; do not replace a deployed client until its
behavior and compatibility are explicitly approved.

## Gate 3: authorize the deployment switch

Present the operator with the exact source, workspace, unit and configuration
switch, affected services, build hashes, backup and rollback evidence, and
expected service downtime. Obtain **separate explicit approval**. Immediately
before the switch, have the operator confirm the robot is stationary, the
physical E-stop and safe work area are available, and no operator processes
will be interrupted unexpectedly. Stop if conditions change.

Apply only the reviewed switch and approved unit/drop-in changes. Do not
overwrite unrelated local files or host-specific DDS configuration. Preserve
the effective CAN configuration and existing watchdog policy. Obtain explicit
approval immediately before any required systemd reload or service restart;
identify affected dependencies and order first. Do not restart or reconfigure
CAN merely as a precaution. Record the exact actions and resulting artifact
hashes. If switching is incomplete or an expected service fails, keep the
robot out of operation and follow the rollback gate below.

## Gate 4: post-deployment verification and acceptance

Start with passive checks; compare the active source/install paths, artifact
hashes, effective service definitions and live parameters with the approved
manifest. Confirm:

- Expected services and launch components are present; camera streams and
  LiDAR data are available, and the path recorder is operating as expected.
- Both controllers report closed-loop control (state 8) without active errors;
  CAN is healthy; both bus-voltage topics provide fresh data; watchdog state
  and health are observed and unexpected recovery attempts are absent.
- The mux uses the approved joystick, test and navigation inputs and priorities
  with no watchdog lock; wheel calibration, valve settings, DDS, ClickDrive
  speed limit and all other operational values match the approved baseline.
- Generated action/service interfaces and communicating clients agree, and
  valve state and completion topics are available. Confirm that the valve
  mode disabled in the captured configuration remains disabled.

Record any `NO_DATA` observations without changing telemetry timeouts, CAN
timing or recovery policy. Do not treat a transient `NORMAL` observation as
resolution of that separate issue.

Obtain **another explicit operator approval** before functional tests that
could move the robot or actuate the valve. Agree on a safe test area, E-stop
coverage, supervision, expected behavior and stop conditions. Under that
approval, verify the existing joystick/navigation and ClickDrive functions
and valve operation as appropriate, without inducing faults. If tests cannot
be safely performed, record them as pending rather than accepted. The operator
must separately accept the deployment after reviewing results; passing
software tests or passive checks alone is not acceptance.

## Gate 5: rollback if required

Stop operation on failed checks, unexpected motion/actuation, loss of a safety
condition or unexplained configuration drift. The operator decides whether to
roll back and explicitly authorizes the required service stops, restoration,
reloads and restarts. Confirm the robot is stationary and the E-stop and work
area are safe.

Use the freshly verified backup and tested procedure to restore the exact
previous source and external repositories, workspace links, affected
build/install artifacts, interface definitions and compatible clients,
effective unit fragments/drop-ins and host-local configuration. Restore only
affected, reviewed paths; do not extract the historical snapshot over the live
filesystem. A source-only rollback is insufficient if generated interfaces,
installed binaries, links or units were switched. Preserve logs and evidence
of the failed attempt. If the required prior state cannot be restored, leave
the robot out of service and escalate rather than guessing.

After separately approved reloads/restarts, repeat passive source/hash,
service, parameter, CAN, controller, voltage, watchdog, interface and sensor
checks against the pre-deployment inventory. Any motion or valve test again
requires explicit approval. Record rollback results and outstanding defects;
only the operator may authorize returning the robot to service.
