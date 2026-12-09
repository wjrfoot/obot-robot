# Old Guy's Manual documentation inventory

| Document | Purpose |
|---|---|
| [A defensive deadline and independent clocks](Old_Guys_Manual_Clock_Dependency_Case_Study.md) | Case study on a defensive feature that introduced an undocumented clock-synchronization dependency. |
| [Verify the Deployed Environment Before Changing Code](Old_Guys_Manual_Verify_Deployed_Environment_Case_Study.md) | Case study on deployed-version checks, direct diagnostics, and distinguishing a reproduced failure mechanism from a proven root cause. |
| [Turning a Field Failure into a Regression Test](Old_Guys_Manual_Field_Failure_to_Regression_Test.md) | Case study on diagnosing watchdog recovery, testing a field failure, and documenting controlled deployment results. |
| [Managing Communication Between AI Assistants](Old_Guys_Manual_AI_Assistant_Communication.md) | Human-controlled asynchronous collaboration, task dependencies, interruption and authorization boundaries. |
| [OBot-2 robot–laptop repository differences](OBot2_Robot_Laptop_Repository_Differences_2026-12-07.md) | Point-in-time comparison, deployed watchdog hash and commit, and outstanding development tasks. |
| Electronics parts list, pricing, and preferred-vendor request | Future documentation item to inventory the electronics, record current pricing, and capture the requested preferred-vendor information; not part of the view2cams UI work. |
| Outstanding: deployed OBot-2 configuration versus repository | The robot's locally modified OBot-2 `twist_mux` configuration omits `/watchdog_lock`, while the laptop repository's tracked configuration includes a fail-closed lock. The current watchdog intentionally does not publish that topic. Review and reconcile the configuration and other deployed checkout differences separately; do not overwrite the robot configuration as part of the watchdog recovery fix. |
| Outstanding: intermittent watchdog `NO_DATA` | Investigate delayed or missing left ODrive `Get_Error` responses and resulting intermittent `NO_DATA` health warnings; the cause remains unconfirmed. |
| Outstanding: reproducible robot deployment | Reconcile robot and laptop repository differences and establish a reproducible deployment procedure while preserving local changes. |
