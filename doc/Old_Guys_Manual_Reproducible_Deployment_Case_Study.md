# The Old Guy's Guide to AI-Assisted Software Development

## Case Study: From a Working Prototype to a Reproducible Deployment

**Project:** OBot-2 Fumigation Spray Robot

**Date:** December 8, 2026

### 1. A Working Robot Is Not Necessarily a Reproducible Robot

OBot-2 had reached a point where its major functions were working. The operator could drive the robot, use camera-based click-to-drive, observe sensor information and operate the spray valve.

However, development had taken place across multiple computers, Git branches and ROS workspaces. Some corrections had been made directly on the robot during field testing. Other improvements had been developed on the laptop.

Although the robot worked, we could not confidently answer a fundamental engineering question:

**Could we build another robot using the software currently stored in GitHub and obtain the same functionality?**

With OBot-3 already under construction, this was no longer merely a theoretical concern.

### 2. Establishing Ground Truth

Rather than assuming that the Git repository represented the operational robot, we assigned Copilot to examine the actual installation.

The investigation identified:

- 21 differing shared files.
- Four robot-only files.
- 18 laptop-only files.
- Different Git branches and revisions.
- Robot-specific controller calibration.
- Differences in launch files and velocity command routing.
- An independently maintained ROS interface package.
- Locally modified external dependencies.
- Systemd service overrides that were not fully represented in the repository.

Some differences were intentional engineering decisions. Others were consequences of development and troubleshooting.

Simply replacing the robot's files with those from the laptop could have introduced substantial regressions.

### 3. The Importance of Human Engineering Knowledge

During reconciliation, the AI assistants identified undervoltage as one of the motor controller conditions eligible for automatic recovery.

ChatGPT initially questioned whether undervoltage should be included.

The human operator explained that previous physical testing had demonstrated transient undervoltage conditions when the robot encountered an obstruction. Automatic recovery from this condition was an intentional engineering decision.

The software policy was preserved, and the documentation was corrected.

This illustrates a limitation of AI-assisted development: the source code may describe what the system does, but it does not necessarily explain why a particular decision was made.

The human engineer may possess experimental knowledge that is not available to either AI assistant.

### 4. Preserve Before Changing

Before attempting reconciliation, we created a snapshot of the operational installation.

The backup included source repositories, workspace configuration, external dependencies, selected build artifacts, generated ROS interfaces, systemd configuration and network-related settings.

The backup was copied from the robot to the development laptop.

Checksums were verified independently on both computers. Archive contents were inspected, and restoration of the service configuration was tested in a separate staging directory.

The original operational workspace was preserved throughout the deployment.

These activities established a practical rollback capability, although they did not constitute a complete bare-metal disaster recovery test.

A backup is considerably more useful when its integrity and restoration procedure have been verified before it is needed.

### 5. Reconciliation Rather Than Replacement

The objective was not to make the laptop and robot directories identical.

Instead, we separated generic development configurations from the configurations required by OBot-2.

Dedicated OBot-2 profiles were established for:

- Robot bringup.
- Motor controller configuration and wheel calibration.
- Velocity command routing.
- Spray valve operation.
- Systemd services.
- External software dependencies.

External dependencies were pinned to identifiable Git revisions, and required local modifications were represented as patches.

This approach preserved the operational characteristics of OBot-2 without unnecessarily restricting future development.

It also established a pattern for supporting additional robots from a common software repository.

### 6. Independent Builds

The reconciled software was built in a new workspace on the development laptop and subsequently in a separate workspace on the robot.

| Measurement | Development laptop | Raspberry Pi 5 |
|---|---:|---:|
| Packages built | 11 | 11 |
| Build time | 82.22 seconds | 155.98 seconds |
| Selected tests passed | 179 | 170 |
| Selected tests skipped | 0 | 9 |

The nine skipped robot tests required viewer source code maintained in the separate laptop repository. Those tests passed on the laptop.

The build times should not be interpreted as a controlled hardware benchmark. The Raspberry Pi build deliberately restricted compilation parallelism and scheduling priority to avoid interfering with the operational robot.

Nevertheless, the exercise demonstrated that the Raspberry Pi could build the reconciled software without exhausting available resources or generating current power or thermal warnings.

The new workspace also demonstrated that successful compilation did not depend on undocumented files in the existing operational workspace.

### 7. Testing Beyond Compilation

Successful compilation was only one acceptance criterion.

Additional verification included:

- Watchdog regression tests.
- Motion control tests.
- Valve control tests.
- Robot-specific launch configuration tests.
- Generated ROS interface comparisons.
- Cross-computer communication tests using simulated service and action endpoints.
- Comparison of operational and candidate parameter values.

The AI assistants made it practical to perform substantially more automated testing than would normally have been economical for a small development team.

However, automated testing did not eliminate the need for physical testing.

### 8. Deployment Gates

Deployment was divided into explicit stages.

**Gate 1 — Establish operational ground truth.**

Inspect the running installation, verify backups, examine controller health, check clock synchronization and establish baseline telemetry.

**Gate 2 — Build and verify the candidate.**

Create an independent robot workspace, build the candidate software and perform hardware-free tests.

**Gate 3 — Switch the deployment.**

Obtain human authorization, stop the affected services, install the reviewed configuration changes and verify the resulting service definitions.

**Gate 4 — Verify operation.**

Start services in a controlled sequence, verify controller readiness, examine passive telemetry and conduct human-operated functional tests.

**Gate 5 — Rollback if required.**

Retain a verified procedure for returning to the original installation if the candidate fails acceptance.

Each stage had defined acceptance criteria and stopping conditions.

The AI assistant was not authorized to proceed automatically through every stage.

### 9. Reversible Deployment

The original robot workspace was:

`/home/pi/obot_ws`

The candidate workspace was:

`/home/pi/obot2_candidate_ws`

Rather than overwriting the original workspace, we used systemd service drop-ins to select the candidate installation.

The existing service definitions, CAN configuration and DDS configuration were preserved.

This provided a relatively simple means of returning to the previous installation without rebuilding software or restoring the entire workspace from backup.

The principle is applicable well beyond robotics:

**Whenever practical, deploy a replacement alongside the working system rather than destroying the working system during installation.**

### 10. Quantitative Acceptance

Before deployment, the watchdog was observed for five minutes while the robot remained stationary.

The same observation was repeated after deployment.

| Measurement | Original | Candidate |
|---|---:|---:|
| Health messages received | 300 | 301 |
| NO_DATA messages | 7 | 5 |
| NO_DATA percentage | 2.33% | 1.66% |
| Entries into NO_DATA | 6 | 4 |
| Longest observed episode | 2.000 seconds | 1.998 seconds |
| Estimated missing messages | 0 | 0 |

The candidate met the previously established acceptance thresholds.

No unexpected watchdog recovery attempts, active motor controller errors, new CAN fault-counter increments or current Raspberry Pi power warnings were observed during the candidate observation.

The small reduction in NO_DATA frequency was not considered sufficient evidence of an improvement. The purpose of the comparison was to establish that the deployment had not produced an apparent deterioration.

### 11. Managing Engineering Uncertainty

During the acceptance process, several outstanding issues remained:

- Intermittent watchdog NO_DATA indications.
- An isolated controller manager timing overrun.
- Historical Raspberry Pi undervoltage and throttling indications.
- Differences between independently compiled binary hashes.
- Incomplete motor controller firmware and stored configuration provenance.

These observations were documented rather than ignored.

However, they were not automatically converted into new development assignments.

The engineering team distinguished between issues that prevented deployment acceptance and issues that warranted future investigation.

This distinction is particularly important when working with AI assistants. An assistant can readily spend considerable time investigating an interesting technical problem that is not essential to the current assignment.

The objective was to establish a reproducible operational baseline, not to eliminate every known imperfection in the robot.

### 12. Human Functional Acceptance

After the passive verification was completed, the human operator drove the robot around the shop.

The following functions were reported to work properly:

- Manual driving using the viewer.
- Camera-based click-to-drive.
- Spacebar stop.
- Spray valve operation.
- Spray valve cancellation.

The PS4 joystick and its deadman function were not tested. Other individual checklist details were not separately confirmed.

The candidate was accepted as the operational baseline for continued development and supervised operation.

This was not a claim that every possible operating condition or safety function had been exhaustively tested.

### 13. The Three-Member Development Team

The exercise involved three complementary participants.

**The human engineer** supplied project history, physical observations, engineering judgment, authorization and functional testing.

**ChatGPT** assisted with architecture, assignment definition, independent review, acceptance criteria and documentation.

**GitHub Copilot** inspected repositories, implemented changes, built software, executed tests, collected evidence and performed authorized deployment operations.

The human also transferred information between the two AI assistants.

Independent review was valuable because an assistant performing an implementation may not identify all the assumptions underlying its own work.

The human remained responsible for resolving disagreements, establishing priorities and authorizing changes to the physical system.

### 14. Controlling the Scope of AI Assignments

During this project, the assistants encountered numerous opportunities for additional investigation.

Some were legitimate future engineering tasks. Others were minor discrepancies that did not affect the current objective.

The team repeatedly used instructions such as:

- Document the observation.
- Do not investigate it during this assignment.
- Do not change the operational configuration.
- Stop when the acceptance criteria have been satisfied.
- Request human authorization before proceeding.

These instructions were not merely administrative overhead. They helped prevent unnecessary work and protected the operational system from unintended changes.

A successful AI assignment should end when its acceptance criteria are met, not when the AI runs out of things it could improve.

### 15. Applying the Lessons to OBot-3

OBot-3 provides an opportunity to independently validate the installation process.

Rather than copying the working installation from OBot-2, the objective should be to install OBot-3 using the documented procedures, identified software revisions and pinned dependencies.

Any missing instructions or undocumented requirements discovered during installation should be treated as deficiencies in the installation process.

This will provide a stronger test of reproducibility than rebuilding software on an existing development computer.

### 16. Lessons Learned

The principal lessons from this exercise are:

1. Working software and reproducible software are different engineering achievements.
2. The deployed system must be examined rather than assumed to match the repository.
3. Human engineering knowledge must be preserved in documentation.
4. Backups should be independently verified.
5. External dependencies should be identifiable and reproducible.
6. Deployment should be reversible whenever practical.
7. Automated tests and physical acceptance tests serve different purposes.
8. Outstanding issues should be documented and prioritized rather than automatically investigated.
9. AI assistants require explicit scope, authority and stopping conditions.
10. The human engineer remains responsible for acceptance of the physical system.

AI assistance made this level of engineering discipline practical for a small development team.

The achievement was not simply that the robot continued to work. It was that the team could explain how its software was assembled, tested, deployed, accepted and, if necessary, replaced with the previous installation.

### Related records and case studies

- [OBot-2 deployment results](OBot2_Deployment_Results_2026-12-08.md) and
  [reconciliation implementation plan](OBot2_Reconciliation_Implementation_Plan.md):
  detailed validation, deployment and acceptance records.
- [Verify the Deployed Environment Before Changing Code](Old_Guys_Manual_Verify_Deployed_Environment_Case_Study.md):
  establishing the running software version before diagnosing a failure.
- [Turning a Field Failure into a Regression Test](Old_Guys_Manual_Field_Failure_to_Regression_Test.md):
  watchdog recovery diagnosis and regression testing.
- [A defensive deadline and independent clocks](Old_Guys_Manual_Clock_Dependency_Case_Study.md):
  a cross-computer clock dependency exposed by physical testing.
- [Managing Communication Between AI Assistants](Old_Guys_Manual_AI_Assistant_Communication.md):
  human-controlled collaboration and authorization boundaries.
