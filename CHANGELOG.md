# Development history

The public-review line starts from V6 (`2463d99`). Source IDs below identify preserved local history. Clean snapshots omit the machine archive and IDE state, generalize connection details and preserve each corresponding TeamCode tree. Their Git IDs differ. The tags name team milestones separately from FIRST's SDK tags.

| Original | Publication snapshot | Milestone and scope |
| --- | --- | --- |
| `2463d99` → `6d12b28` | V7 included in next snapshot | Odometry development. The V7 workspace ZIP stays private. |
| `e983f73` | `team-v10.3.7` | Three Ball RPM Fix, historical models and validation. |
| `ac6622b` | `team-v10.3.8` | Three Ball Reliability, classified faults, cooldown and late marks. Rollback reference. |
| `57671f2`, `020dc83`, `c63ab0e` | `team-v10.3.9` | Notebook, wireless sync evidence, fresh bulk reads, loop pacing, transfer and recovery records. |
| `e1f7cce`, `82b76cb` | In next research snapshot | Installation digest and registration, hardware separation. |
| `7e04838`, `d194504`, `86475dc` | `research-v10.3.12` | Offline replay, coupled dynamics, observer and planning studies. |
| `f2e0aad`, `936d2e6` | `80476fd` | Paused lab, studio and partial offline experiments. Adds four lab classes to the baseline. |
| Publication preparation | Review branch | Portable sync, offline checks, release packaging and guides. No changes to Java or safety gates. |

See [controller history](FTC_Robot_Project/FTCRobotController/research/CONTROLLER_HISTORY.md), [decisions](FTC_Robot_Project/FTCRobotController/research/DECISION_LOG.md) and [previous variants](FTC_Robot_Project/FTCRobotController/TeamCode/reference). Older START_HERE files, replacement ZIPs and patch notes are historical. Do not overlay them onto the active tree.
