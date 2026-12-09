# Managing Communication Between AI Assistants
### Automating communication without surrendering project control

**December 8, 2026 — OBot/SprayBot Development Project**

## 1. The three-member development team

The OBot development process has evolved into a collaboration between three participants with distinct responsibilities.

| Participant | Primary responsibility |
|---|---|
| Human engineer | Project direction, engineering judgment, historical knowledge, physical testing and authorization |
| ChatGPT | Architecture, planning, troubleshooting strategy, independent review and documentation |
| GitHub Copilot | Source-code investigation, implementation, testing, Git operations and interaction with the deployed environment |

These roles are not exclusive. Their overlap provides opportunities for independent review and error detection.

The human engineer remains the project leader and final decision-maker.

## 2. The current communication process

Communication between ChatGPT and Copilot currently relies on the human engineer copying and pasting information between the two applications.

A typical development cycle consists of:

1. The engineer discusses a problem or objective with ChatGPT.
2. ChatGPT develops a proposed approach and instructions for Copilot.
3. The engineer reviews and transfers those instructions.
4. Copilot investigates or implements the requested work.
5. The engineer transfers Copilot's findings back to ChatGPT.
6. ChatGPT reviews the results and recommends the next action.
7. The engineer approves, modifies or rejects that recommendation.

This process works reasonably well but requires considerable manual intervention. Long diagnostic reports can be particularly cumbersome to transfer.

### Asynchronous collaboration

The sequence does not always have to be strictly serial. The engineer
frequently gives Copilot instructions that have already been approved while
ChatGPT reviews Copilot's latest report. These independent assignments overlap
and reduce idle time without requiring either assistant to authorize the
other's work.

Each assignment and report should carry a task identifier, its objective,
scope, acceptance criteria and relevant baseline or revision. The identifier
helps the engineer associate a report with the right assignment even when
responses arrive out of order.

Dependencies must be explicit. Work that requires a review, decision, test
result or earlier change must wait for that prerequisite and the engineer's
authorization; it must not proceed on an assumed outcome. Independent work
can overlap only when its scope and shared resources do not conflict. Reports
should identify completed prerequisites, pending dependencies and any
conflicting changes.

The engineer can interrupt, pause or redirect either assignment when new
evidence or a safety concern appears. A pending review or transferred report
does not expand the active assignment. Automated communication can deliver
information and proposed next steps, but only the engineer can authorize
work beyond the approved scope.

## 3. The unexpected value of manual communication

Although copying and pasting appears inefficient, it provides an important control mechanism.

The human engineer has an opportunity to review the information being exchanged, interrupt an investigation, correct an assumption or redirect the project.

An example occurred during the December 2026 repository reconciliation.

Copilot discovered that the watchdog's automatic recovery mask included DC bus undervoltage, despite documentation indicating that undervoltage was excluded. ChatGPT initially interpreted this as a potential safety-policy defect.

The engineer explained that undervoltage recovery had been intentionally included following field testing in which the robot experienced undervoltage faults when encountering physical obstructions.

The appropriate correction was therefore to update the documentation rather than change the watchdog's behavior.

Without human intervention, two cooperating AI assistants might have agreed on an apparently reasonable but inappropriate software change.

Independent AI agreement does not establish engineering correctness.

## 4. The danger of excessive integration

Direct, unrestricted communication between AI assistants could introduce several problems:

- Pursuing increasingly minor problems unrelated to the original objective.
- Expanding the scope of an assignment without authorization.
- Reinforcing each other's incorrect assumptions.
- Repeatedly investigating issues that have already been resolved.
- Performing unnecessary refactoring.
- Consuming excessive computing resources and AI usage allowances.
- Losing the distinction between a proposed action and an authorized action.
- Making physical-system changes without adequate operator oversight.

These behaviors can be described collectively as going down a rabbit hole.

An individual AI assistant can already exhibit these behaviors. Connecting multiple assistants in an unrestricted feedback loop could amplify them.

The ability to automate a process does not establish that the entire process should be automated.

## 5. Controlled automation

A preferable approach would automate information transfer while retaining human approval at important decision points.

Potential mechanisms include shared Markdown files, structured task descriptions, standardized completion reports and a common project decision log.

A task description should identify:

- The objective.
- The authorized scope.
- The relevant environment.
- The actions permitted and prohibited.
- The acceptance criteria.
- The conditions requiring the assistant to stop and consult the engineer.

A completion report should identify the work performed, files modified, tests conducted, results, assumptions, unresolved problems and recommended next steps.

The communication mechanism should not automatically authorize execution of a newly proposed task.

## 6. Levels of integration

| Level | Description | Human control |
|---|---|---|
| 0 | Manual copying and pasting | Very high |
| 1 | Shared files and standardized reports | Very high |
| 2 | Automated transfer with human approval | High |
| 3 | Bounded AI-to-AI collaboration within an approved task | Moderate to high |
| 4 | Unrestricted autonomous AI-to-AI collaboration | Low |

The OBot project currently operates primarily at Level 0.

Levels 1 and 2 appear to offer substantial opportunities for improved efficiency without sacrificing engineering oversight.

Level 3 may be appropriate for narrowly defined, low-risk activities such as isolated unit testing or documentation consistency checks.

Level 4 is not recommended for this project.

## 7. Recommended operating rules

AI assistants should stop and consult the engineer when:

- The original task has been completed.
- An unexpected engineering decision is required.
- A proposed change affects physical safety.
- The investigation requires expanding the authorized scope.
- Evidence conflicts with established project history.
- Progress has stalled or investigations are becoming repetitive.
- Deployment, service restarts or physical testing are required.

Assistants should record unrelated discoveries for future consideration rather than automatically pursuing them.

A successful AI assignment should end when its acceptance criteria are met,
not when the AI runs out of things it could improve.

## 8. Conclusion

The objective of AI-assisted engineering is not to remove the engineer from the development process. It is to reduce the amount of routine work the engineer must perform while improving the quality of engineering decisions.

The preferred communication architecture is therefore one that minimizes clerical effort while preserving human judgment, independent review and explicit authorization.

**Automate the communication, not the authority.**
