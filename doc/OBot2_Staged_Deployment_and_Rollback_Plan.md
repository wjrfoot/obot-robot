# OBot-2 staged deployment and rollback plan

Status: **proposal only**. The reconciliation candidate is accepted for a
development checkpoint, not for deployment. No step below authorizes a
robot-side change, build, service restart, motion or induced fault.

The detailed, as-yet unexecuted service switch and rollback commands are in
the [Gate 3 proposal](OBot2_Gate3_Deployment_Proposal.md); its unresolved
preconditions must be satisfied and reviewed before those commands are used.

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

### Clock synchronization before deployment

On both pi-bot-2 and ros-24, record UTC time and `timedatectl status`,
including synchronization state and the active time service. Record source,
offset and estimated error from the active synchronization service when
available. To compare the hosts independently, take several bounded
round-trip samples: record the ros-24 UTC time immediately before and after a
read-only SSH request for pi-bot-2 UTC time. For each sample, compute the
robot time minus the laptop midpoint and retain the round-trip duration; the
half-round-trip is an uncertainty bound only if the robot timestamp was
obtained between those two laptop readings and the clocks did not step.
Use low-latency samples and report the offset with its uncertainty, rather
than treating a one-way timestamp as an exact measurement.

The operator must approve an acceptable offset and uncertainty for the
installed client/server versions before the check. If either host is not
synchronized, the bound is too large to decide, time steps during measurement,
or the offset exceeds the agreed tolerance, stop for review. Do not change
clock or synchronization settings as part of this observation.

### Baseline watchdog health observation

Use the operator-accepted five-minute stationary observation already
recorded as the comparison baseline. Repeat a comparable five-minute
stationary observation after switching. Longer or representative periods may
be appropriate in a later, separately authorized investigation.
Record the period, watchdog version, restart times, host clocks, observation
location, ROS domain/DDS settings, publication QoS and expected one-second
health publication cadence. Use a read-only subscriber to
`/obot2/watchdog/health` (`std_msgs/String`) with compatible QoS, and record
each received value with the observer's monotonic receipt time and UTC time.
Do not publish commands or change watchdog parameters.

Report the number and fraction of received `NO_DATA` samples, the number of
observed transitions into `NO_DATA`, and the duration of observed runs from
their first `NO_DATA` sample to the next non-`NO_DATA` sample. Mark runs
already in progress at the beginning or end as censored. Record missing
messages, discovery loss, observer disconnects, watchdog restarts and
coverage gaps separately; do not infer `NO_DATA` or `NORMAL` during gaps.
Use received-sample percentages, not a claim about exact time spent in a
state, and do not attribute gaps to the watchdog without evidence. Preserve
the raw observations and summary for comparison.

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

For a future offline deployment, a Git bundle transfer of verified pinned
repositories and patches is a possible option. It has not been implemented
or validated as part of this deployment preparation.

## Gate 2: authorize an isolated robot-side build

Only with explicit operator approval, prepare a separate candidate checkout and
workspace without modifying the current checkout, workspace links, installed
units or running services. Use the approved commit and pinned external
revisions and reviewed patches; ensure exactly one valve-interface package is
discovered. Build the candidate and affected dependents in that separate
workspace. Record build inputs, compiler output, generated interface/type
support and artifact hashes; verify installed package resolution and run
appropriate hardware-free regressions.

Favor a side-by-side architecture: keep the current operational checkout,
workspace, source links, build/install trees and effective service definitions
intact and select the separately built candidate through a reviewed service
configuration switch. Capture the original selection and all applicable
fragments/drop-ins, and verify that the original workspace remains usable
without rebuilding. If this architecture cannot be used for a particular
component, document the exception and obtain approval of a tested alternative
before switching.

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
robot out of operation and request operator review. Do not automatically
initiate rollback; the rollback gate requires explicit authorization.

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

Repeat the clock checks from Gate 1 on both hosts, including the bounded
round-trip comparison, and record the results against the same approved
tolerance. Stop for review if synchronization or uncertainty is unacceptable.

Repeat the baseline `NO_DATA` observation using the same subscriber, QoS,
duration, discovery settings and as comparable operating conditions as
practicable. Record the same received-sample percentage, observed transitions,
run durations, censored runs, gaps and raw data. Compare the periods side by
side, including differences in workload, coverage and restart timing; report
the results as observations, not proof of cause or statistical equivalence.
If the planned observation cannot be completed, mark comparison and deployment
acceptance pending. Provisional deployment review criteria are watchdog
state `NORMAL` throughout; at most 15 `NO_DATA` health messages and at most
5% of health messages received; no continuous `NO_DATA` episode longer than
three seconds; no unexpected recovery attempts, active motor controller
errors, new CAN communication faults or current Pi undervoltage or
throttling warnings; and no material increase in missing health messages.
The baseline had zero estimated missing messages. Materiality remains an
operator judgment; record gaps and uncertainty separately. Failed criteria
or unexpected behavior require operator review, not automatic rollback.
Do not investigate or correct `NO_DATA` during reconciliation, or change
telemetry timeouts, CAN timing or recovery policy. A transient `NORMAL`
observation does not resolve that separate issue.

Obtain **another explicit operator approval** before functional tests that
could move the robot or actuate the valve. Agree on a safe test area, E-stop
coverage, supervision, expected behavior and stop conditions. Under that
approval, verify the existing joystick/navigation and ClickDrive functions
and valve operation as appropriate, without inducing faults. If tests cannot
be safely performed, record them as pending rather than accepted. The operator
must separately accept the deployment after reviewing results; passing
software tests or passive checks alone is not acceptance.

The December 8 passive results are recorded in
[OBot2_Deployment_Results_2026-12-08.md](OBot2_Deployment_Results_2026-12-08.md).
The human-operated
[functional acceptance checklist](OBot2_Functional_Acceptance_Checklist.md)
records the reported test scope and operator acceptance.

## Gate 5: rollback if required

Stop operation on failed checks, unexpected motion/actuation, loss of a safety
condition or unexplained configuration drift. The operator decides whether to
roll back and explicitly authorizes the required service stops, restoration,
reloads and restarts. Confirm the robot is stationary and the E-stop and work
area are safe.

Prefer switching the approved service configuration back to the original,
untouched operational workspace and restoring its captured effective unit
fragments/drop-ins and host-local selection. Verify the original workspace
and its compatible clients/interfaces remain intact before switching; do not
rebuild or restore individual software files when the intact prior workspace
is available. If an approved exception modified those files, use the freshly
verified backup and tested procedure to restore the exact affected source,
build/install artifacts, links, interfaces and compatible clients. Restore
only affected, reviewed paths; do not extract the historical snapshot over the
live filesystem. A source-only rollback is insufficient if generated
interfaces, installed binaries, links or units were switched. Preserve logs
and evidence of the failed attempt. If the required prior state cannot be
restored, leave the robot out of service and escalate rather than guessing.

After separately approved reloads/restarts, repeat passive source/hash,
service, parameter, CAN, controller, voltage, watchdog, interface and sensor
checks against the pre-deployment inventory. Any motion or valve test again
requires explicit approval. Record rollback results and outstanding defects;
only the operator may authorize returning the robot to service.
