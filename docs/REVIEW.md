# Engineering review and measured costs

Original baseline c63ab0e, paused work 936d2e6. [Source lineage](../CHANGELOG.md) · [Command reference](TOOLS.md) · [Release gate](RELEASES.md)

## Work already covered

The Windows collector owns read-only file transfer. Studio's analysis.py supplies session metrics and registry.json describes the frozen hardware and models. Keep its unfinished dashboard separate. The offline folder supplies replay, PI, Kalman, RLS, disturbance and predictive policies. The new CLI indexes Java symbols, connects existing parsers and runs existing checks. Repeated broad scans, rereading raw CSVs and replaying successful logs were the avoidable work. Detailed output remains local.

## Rehearsal

On Windows with Python 3.14, the pinned numerical packages and JDK 25, both original Git exports passed offline Android debug assembly. The production modules have identical tree IDs across each original and corresponding review snapshot. All 65,691 controller, scheduler and watchdog assertions passed. The simulated harness parsed 251 synthetic files, including injected timing and electrical faults. Mocked Windows sync tested identity, deduplication and revisions. Six synthetic identification checks and an irregular-step fit passed. The private [archive](DATA.md) reproduced 115.544, 104.906 and 48.569 RPM. The newer transfer remains unidentified. No on-device testing was performed for this review. The [first hosted check](https://github.com/IsaacDang553/FtcRobotController/actions/runs/51882974593) stopped during Android setup before tests ran. The updated workflow checks the Windows runner’s installed SDK and requests only missing packages. See [branch checks](https://github.com/IsaacDang553/FtcRobotController/actions/workflows/check.yml?query=branch%3Acodex%2Fpublication-review) for the current result.

## Benchmark

One local run of `python -B tools/benchmark.py` at review commit 009112c with FTC_ARCHIVE set to the frozen ZIP. Each pair uses a fresh Python process, first rebuilding the relevant index or cache, then reusing it. The script compares parsed outputs excluding cache counters. Times include process startup. File and OS caches were uncontrolled. These are proxies for repeat work, not a measured before-and-after of human effort or token use.

| Query | Rebuild ms | Repeat ms | Rebuild → repeat workload | Repeat stdout bytes |
| --- | ---: | ---: | --- | ---: |
| Flywheel state | 481 | 271 | 146 → 0 Java parses | 1,370 |
| Latest eligible session | 552 | 317 | 12 → 0 CSV parses | 691 |
| Historical comparison | 377 | 399 | 12 → 0 CSV parses | 3,082 |
| HomeShotRoutine dependencies | 357 | 217 | 146 → 0 Java parses | 854 |
| Resume paused work | 375 | 250 | 146 → 0 Java parses | 671 |
| Synthetic flywheel smoke case | 993 | 923 | 5 → 0 policy trials | 548 |

The comparison took 22 ms longer on the repeat. Archive hashing is retained even on cache hits. All queries take one CLI invocation each. Available context size proxies before summarization were 11,650 bytes for the index, protocol and controller, 1,081,332 bytes for all active Java, 10,460 bytes for the index and handoff, 308,020 bytes for the latest sample and timing CSV pair and 944,555 bytes for the twelve eligible CSVs. A targeted manual reader may need fewer bytes. No token counter or prior tool-call trace was available.

A documentation diff (`validate changed --base HEAD~1` at 009112c) ran one check group in 3.24 s. The code-bearing range from 80476fd ran all four groups in 31.00 s with a warm Gradle cache. Different scopes prevent a direct speed comparison. Use a full commit ID or HEAD~1 in cmd.exe because a caret can escape the next character. Automated fixtures verified source refresh, deduplication, changed data, corrupt rows, registry changes and invalid hash rejection. Changing the simulation seed caused a cache miss. Validation never reuses a cached pass.

## Boundaries

Private history includes an oversized workspace ZIP. Never push the original development branches or use blanket pushes. The publication line is a separate descendant of the previously verified fork master. Review all measured summaries, embedded charts, session identifiers and license notices before publishing. Confirm contributor permission and check remote refs again. Keep the Windows operator installation and course files private. Only reviewed development artifacts belong in CI. Retain an independent encrypted backup.

Future work should test the runner under fault injection, add a separately confirmed hardware profile and only then consider expanding the session reader. There is no hardware inference from filenames. Never infer a missed shot from an empty observation.
