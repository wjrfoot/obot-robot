# OBot-2 operator functional acceptance checklist

Status: **operator acceptance recorded December 8, 2026** for continued
development and supervised operation. The operator reported manual driving
using viewer controls, click-to-drive, spacebar stop and spray valve
operation appeared to work properly, with no apparent regressions. Spray
valve cancellation was also tested successfully. The PS4 joystick and its
deadman function were not tested. Other individual substeps, timings and
telemetry were not supplied. The remaining checklist items below were not
separately confirmed as tested; unchecked boxes do not assert that they
failed or definitely were not exercised.

The human operator performs all motion and valve tests. Copilot may collect
passive telemetry and journal evidence only; it must not command motion,
actuate the valve, change parameters or initiate rollback.

## Before testing

- [ ] Operator explicitly authorizes functional testing, identifies a safe
  area and observers, confirms the E-stop is available and supervised, and
  keeps people clear of the robot and valve.
- [ ] Confirm intended tests, expected behavior, speed/space limits and stop
  conditions. Begin stationary; do not induce faults. Stop immediately for
  unexpected motion, actuation, faults, loss of communications or unsafe
  conditions; secure the robot and seek operator review.
- [ ] Confirm candidate services and CAN are healthy; observe watchdog state,
  health and both bus-voltage topics. Record pre-existing warnings, including
  intermittent `NO_DATA`, rather than treating one sample as a diagnosis.
- [ ] If passive telemetry or journal collection is requested, agree on
  observation times and record gaps, warnings and operator actions. Do not
  change configuration or publish commands from the observer.

## Operator-performed checks

Record each item as **pass / fail / pending**, with time and observations.
Only test capabilities the operator intends to use and can exercise safely.

- [ ] **Cameras and LiDAR:** Verify front/rear views and LiDAR display update
  correctly in the separate laptop viewer; confirm orientation and expected
  surroundings.
- [ ] **Joystick (not tested):** Verify intended low-speed forward/reverse and
  left/right response, deadman function, stopping on release, and the normal
  operator stop/E-stop procedure as safely appropriate.
- [ ] **Navigation/mux:** Where navigation is an existing operator-used
  function, verify its normal command path and expected joystick priority or
  takeover behavior; mark pending if not safely available.
- [ ] **Viewer directional controls:** Verify forward, reverse, left and
  right, including stop on release and the displayed speed selection/limit.
- [ ] **Viewer ClickDrive:** Verify the existing target selection, TURN and
  GO behavior and STOP using a clear, short, operator-selected test area.
  Verify behavior, not an assumed calibration tolerance.
- [ ] **Odometry and path:** During the approved movement, verify the viewer
  telemetry and recorded path update in the expected direction; check the
  existing path-clear function only when safely stopped.
- [ ] **Valve:** With a safe discharge arrangement, verify the operator-used
  circle and square modes, expected configured durations and valve
  state/completion feedback. Confirm triangle remains disabled without
  forcing it to actuate. Check normal cancellation only if safe and
  separately agreed.
- [ ] **After tests:** Return the robot to a safe stationary state and verify
  the valve is closed. Review watchdog health, controller errors, CAN,
  current power warnings, relevant journals and any observation gaps.

## Results and decision

- Operator/date:
- Test outcomes and times:
- Telemetry/journal evidence and gaps:
- Unexpected behavior, stop action and outstanding concerns:
- Tests not performed and reason:
- Operator decision: **accept / reject / pending**; any further actions or
  rollback require separate authorization.
