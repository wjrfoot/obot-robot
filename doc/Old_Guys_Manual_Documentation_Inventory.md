# Old Guy's Manual documentation inventory

| Document | Purpose |
|---|---|
| [A defensive deadline and independent clocks](Old_Guys_Manual_Clock_Dependency_Case_Study.md) | Case study on a defensive feature that introduced an undocumented clock-synchronization dependency. |
| [Verify the Deployed Environment Before Changing Code](Old_Guys_Manual_Verify_Deployed_Environment_Case_Study.md) | Case study on deployed-version checks, direct diagnostics, and distinguishing a reproduced failure mechanism from a proven root cause. |
| [Turning a Field Failure into a Regression Test](Old_Guys_Manual_Field_Failure_to_Regression_Test.md) | Case study on diagnosing watchdog recovery, testing a field failure, and documenting controlled deployment results. |
| [Managing Communication Between AI Assistants](Old_Guys_Manual_AI_Assistant_Communication.md) | Human-controlled asynchronous collaboration, task dependencies, interruption and authorization boundaries. |
| [From a Working Prototype to a Reproducible Deployment](Old_Guys_Manual_Reproducible_Deployment_Case_Study.md) | OBot-2 reconciliation, independent builds, reversible deployment and human acceptance; links to detailed results and related case studies. |
| [OBot-2 robot–laptop repository differences](OBot2_Robot_Laptop_Repository_Differences_2026-12-07.md) | Point-in-time comparison, deployed watchdog hash and commit, and outstanding development tasks. |
| Electronics parts list, pricing, and preferred-vendor request | Future documentation item to inventory the electronics, record current pricing, and capture the requested preferred-vendor information; not part of the view2cams UI work. |
| Resolved: deployed OBot-2 configuration versus repository | The OBot-2 profile preserves the deployed mux configuration without a watchdog lock. See the [reconciliation plan](OBot2_Reconciliation_Implementation_Plan.md) and [deployment results](OBot2_Deployment_Results_2026-12-08.md). |
| Outstanding: intermittent watchdog `NO_DATA` | Investigate delayed or missing left ODrive `Get_Error` responses and resulting intermittent `NO_DATA` health warnings; the cause remains unconfirmed. |
| Completed: reproducible OBot-2 deployment baseline | The candidate was built independently and accepted for supervised operation; see the [case study](Old_Guys_Manual_Reproducible_Deployment_Case_Study.md). An independent OBot-3 installation remains a future reproducibility check. |
