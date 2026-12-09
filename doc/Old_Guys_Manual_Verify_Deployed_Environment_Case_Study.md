# Case study: Verify the Deployed Environment Before Changing Code

On November 27, 2026, an operator reported that the view2cams reverse arrow
was rejected with `Manual rejected: Invalid manual direction`. The robot
accepted joystick movement, and the viewer could connect to the ClickDrive
service.

## What happened

1. The AI traced the four viewer buttons to their direction pairs and verified
   that the local motion controller accepted those same pairs. An isolated
   service test using matching interfaces passed all four directions.
2. The AI identified a possible deployment mismatch. An earlier uncommitted
   cancellation change had added a field to the laptop's ClickDrive service
   definition, while the robot could still have the older definition. In an
   isolated mixed-version test, all four direction pairs arrived as `(0, 0)`,
   reproducing the reported rejection.
3. Before establishing exactly what software was deployed and loaded on the
   robot, the AI changed the software: it restored the original service
   definition and adapted the cancellation protection to use existing fields.
   The changes were tested with mocked hardware.
4. The human ran read-only checks on the robot and relayed the results. Those
   checks showed that the robot's source and installed ClickDrive definitions
   matched the original definition, but they did not establish the running
   controller's version or the interface loaded by the viewer at the time of
   the failure.
5. After the human pointed out that SSH was available and authorized its use,
   direct inspection showed that the robot was running an older motion
   controller than the initial operator-testing version. Further inspection
   found a locally modified checkout and robot-specific configuration. The
   human chose a focused deployment that preserved those other modifications.

## What was useful, and what should have happened sooner

The mapping trace and mixed-version service test were useful: they ruled out
an error in the local button mapping and demonstrated a concrete way the
reported rejection could occur. Restoring matching definitions also removed
the demonstrated incompatibility.

However, a successful reproduction is not the same as a conclusively
established root cause. The viewer process's loaded type support at the
original failure was not captured, so the interface mismatch remains a
plausible explanation, not a proven cause of that particular event. The
subsequently identified older controller was a deployment mismatch, but its
presence alone does not prove that it caused the rejection.

The AI should have verified the deployed controller, service definitions and
running processes before deciding that a software change was required. Having
the human repeatedly execute diagnostic commands and relay their output
introduced unnecessary delays. Once authorized, direct read-only SSH made the
investigation more efficient; the human retained control over deployment
decisions and physical robot operation. No movement or spray commands were
issued during the investigation and deployment.

**Lesson:** Check what is actually deployed and running before treating a
failure as a defect in the current source. Use reproductions as evidence, and
state clearly what they do and do not prove.
