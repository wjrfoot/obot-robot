# Turning a Field Failure into a Regression Test
**Project:** SprayBot / OBot-2
**Date:** December 7, 2026

## The problem
During operator testing, the robot operated normally, but its watchdog continuously reported RECOVERING.

Rather than immediately restarting the watchdog or asking AI to fix the symptom, we collected diagnostic evidence.

## Establishing the facts
We used ROS topic inspection, system service logs, CAN interface statistics and motor controller heartbeats to establish that:

- Both motor controllers were in closed-loop control without active errors.
- CAN communication had experienced a temporary fault during startup but was subsequently healthy.
- The watchdog itself was publishing RECOVERING.
- The operator interface was correctly displaying that information.
- Restarting only the watchdog restored NORMAL.
This eliminated several possible causes and substantially narrowed the investigation.

## Using AI to investigate
ChatGPT helped interpret the diagnostic information and prepare a narrowly scoped assignment for GitHub Copilot.

Copilot examined the source code and identified a recovery-state transition that could leave the watchdog indefinitely in RECOVERING following a communication interruption.

Importantly, Copilot was instructed to reproduce the failure in a unit test before correcting the code.

## Verification
The regression test failed against the original implementation and passed after the correction.

The corrected watchdog requires fresh evidence of healthy CAN communication and healthy controller operation before declaring NORMAL.

The complete watchdog test suite reported 30 passing tests. Coding standards and whitespace checks also passed.

Physical deployment and acceptance testing remained pending at this documentation checkpoint.

## An additional discovery
During the investigation, Copilot discovered differences between the deployed robot configuration and the configuration tracked in Git.

Rather than automatically reconciling those differences, it reported them as a separate issue. This avoided introducing unrelated changes into a working robot.

## Lessons learned

1. Collect evidence before restarting a malfunctioning component.
2. Distinguish a displayed symptom from its underlying source.
3. Give AI a specific problem supported by diagnostic evidence.
4. Require a failing regression test before implementing the correction.
5. Preserve existing safety behavior.
6. Keep unrelated problems outside the current assignment.
7. Verify the deployed environment rather than assuming it matches the repository.
8. Preserve working versions in Git before undertaking additional development.

## Why AI changes the economics of testing
Before AI-assisted development, constructing a regression test for an intermittent hardware-related failure could require more development time than seemed economically justified.

AI makes this process considerably more practical. In this case, the failure could be reproduced in software without repeatedly subjecting the physical robot to CAN communication faults.

The regression test also becomes a permanent asset, protecting against the reintroduction of the same defect during future development.

The objective is not merely to fix today's problem. It is to make the software more reliable with every problem encountered.

## Deployment and acceptance results

After review, the correction was deployed to OBot-2 on December 7, 2026. The robot's existing modified and untracked files were backed up, and the reviewed changes were applied without changing its deployed `twist_mux` configuration. Only the watchdog package was rebuilt; its robot-side test suite passed 26 tests. The running service was restarted only after the operator approved and stationary wheel and odometry feedback was checked.

The laptop suite passed 30 tests; the robot's locally modified node-test file lacked four pre-existing laptop health/voltage and CAN-state test cases, accounting for the difference. The reviewed recovery regression was included on both systems. The deployed `core.py` SHA-256 was `7d9d5527a347ebf35c84c52bd838fc5a7c193661db7fcd8c38b548fe5e15e5b8`, matching the file in laptop commit `aa2cf9319994286d0325cf9e255f63eae294fa2d`.

After restart, the watchdog state remained NORMAL during observation, and both controllers reported closed-loop state 8 with no heartbeat, active, or disarm errors. CAN reported ERROR-ACTIVE with zero current transmit and receive error counters, both bus-voltage readings were available, and no recovery attempts appeared in the post-restart journal. The restarted service resolved to the corrected source, whose hash matched the laptop's corrected source.

Health was not consistently NORMAL: it intermittently reported NO_DATA. In a subsequent 40-second observation, 3 of 40 health readings were NO_DATA; these coincided with the passively observed left controller's `Get_Error` response being more than two seconds old. The cause was not established. The operator accepted deployment of the RECOVERING state-machine correction, but did not accept the intermittent NO_DATA behavior; a sustained healthy result was not established.

No robot motion or intentional CAN fault was commanded during deployment or verification. Investigation of the NO_DATA warning and reconciliation of the [repository and deployed-configuration differences](OBot2_Robot_Laptop_Repository_Differences_2026-12-07.md) remain separate outstanding tasks.
