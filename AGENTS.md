# Repository handoff

## Default workflow

1. Identify the objective and constraints from the request. Start with the smallest relevant context. Use `ftc.cmd status`, a scoped Git diff or `ftc.cmd context TOPIC` as needed. Reuse unchanged evidence. Open only relevant sections of linked sources. Never dump a dataset into chat.
2. Implement the highest-value authorized change directly. Batch related work. Reserve deep investigation for hard problems, conflicting evidence and safety. Reuse derivations and settled decisions unless new evidence warrants review. Use extra agents only with explicit user authorization and a clear benefit over their cost.
3. Use existing local Python and Java tools for repeat work. Prefer incremental ingestion, dependency-aware deterministic caches and vectorized math where appropriate. Keep detailed logs, derivations and reports in files. Never reuse stale results.
4. Select fresh deterministic checks by affected dependencies. Run full regression, fault tests and Android assembly for significant controller or safety changes and releases. Investigate failures before expanding scope. Safety and scientific integrity take priority over savings.
5. At natural checkpoints preserve unfinished work. Keep CURRENT_STATE.md concise. Link changed decisions, experiments, evidence, dependencies, blockers and next action in the existing records. Avoid duplicate histories.
6. Give short updates only for meaningful progress. Ask only necessary questions. Summarize outcomes, regressions, key metrics and gaps. Suppress passing assertions. Prefer compact tables to long reports. Measure savings when useful and label proxies. Never infer token usage from bytes.

## Project constraints

 Transfer hardware changed, identity unverified. No reuse of Core Hex settings. Read [project rules](FTC_Robot_Project/FTCRobotController/AGENTS.md), [current evidence](FTC_Robot_Project/FTCRobotController/research/CURRENT_STATE.md), [test protocol](FTC_Robot_Project/FTCRobotController/research/TESTING_PROTOCOL.md) and [paused checkpoint](FTC_Robot_Project/FTCRobotController/research/laboratory/CHECKLIST.md) as relevant. Read [history](CHANGELOG.md) before comparing private and review commit IDs.

- Run Git at the root and Gradle in FTC_Robot_Project/FTCRobotController. Use TeamCode/src/main/java only. Preserve historical work, failures and untracked files. No replacing active code from old ZIPs.
- Physical baseline team-v10.3.9, rollback team-v10.3.8. Check the [controller](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeLabVoltageController.java) and HomeWatch, including 2250 RPM target, 2350 raw trip, 100 ms age, 250 ms loop and 20.5 s budget. Never relax guards. Require measured standstill and confirmed cooldown. No automatic fault restart. No device actions without explicit approval.
- [Replay](FTC_Robot_Project/FTCRobotController/research/offline) fits K=558.405857 RPM/V, offset=2.012864 V and time constant=2.584878 s. These describe an archived fit. Never substitute them for deployed PI coefficients. [V10.3.12](FTC_Robot_Project/FTCRobotController/research/v10312) found weak slow/fast separation and no bin-aware accuracy gain. Trial holdouts were inspected. V10.3.15 and unified lab remain unfinished.
- Follow [checks](CONTRIBUTING.md) and [data policy](docs/DATA.md). Update evidence, decision log and next experiment with scope and gaps. Keep generated data, archives and credentials private. Separate local commits from remote publication. Review exact refs and permissions first. Never rewrite, force push, or publish upstream.
