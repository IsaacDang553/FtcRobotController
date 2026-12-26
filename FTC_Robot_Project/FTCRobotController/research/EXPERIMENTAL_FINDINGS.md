# Experimental findings | frozen recovery

[V10.3.12](v10312/README.md) found that a quantization-aware update increased
one-step prediction error on both archived spin-ups. Smooth and rolling friction
gave similar yaw errors across four archived pulses. The observer, trajectory
and graph-policy comparisons are synthetic. No new physical data were collected.

[V10.3.11](v10311/README.md) found a rank-one turn design across four coupled pulses.
The rolling model reduced yaw-rate RMSE from 21.51 to 5.69 degrees/s at one combination
of magnitudes. The split observer predicted the two held-out spin-ups less accurately
than the single-bias filter. Its tracking improvements were observed in simulation only.

The [2026-12-13 reanalysis](offline/README.md) reproduces 48.569 RPM on two
withheld V10.3.9 sessions before the command row and 48.277 RPM through that row
after refitting. Older identification trials favor the historical model.
The controller comparisons are simulated. No new measurements were collected.

[Notebook](CURRENT_STATE.md) · [Model definitions](MATHEMATICAL_MODELS.md)

For the later 404-entry snapshot, see [V10.3.8 latency and observed outcomes](V10_3_9.md)
and its [replay](timing_1038.py). The counts below refer only to the first recovery.

Run `py -3 -B research/audit.py` from the Android project. It reads
`%USERPROFILE%\Documents\FTC-Backup-V1037\Initial-Analysis.zip`. A path argument
selects another ZIP of the same schema. Duplicate basenames stop the audit to avoid
mixing revisions. The script checks archive CRC and manifest hashes, reads top-level
raw CSV entries and leaves nested exports closed. Do not add their rows again.

On 2026-12-12 the frozen and current analysis ZIPs both had SHA-256
`0a5bba77b745829261947b748ad38dcff3b5959523d7e1d970095c3462a1e373`.
378 verified entries comprise 360 CSVs with **23,404 data records** and 18 original
ZIPs. Rows include samples, status, events and observations. Rows are correlated
within sessions. The manifest records modification time, not guaranteed acquisition time.

## Stationary sessions

Select `FlywheelLab-Cal<code>-<digits>.csv`. Use the numeric suffix to join
`-events.csv` and the exact `sample_file` in Observation files. Exclude unlinked
setup failures from powered-session counts but retain them for usability analysis.
Version attribution here is from filenames, not a firmware hash.

| Code | Sample files | Peak ≥2350 RPM | Highest raw RPM | Linked operator-confirmed records |
|---|---:|---:|---:|---:|
| 1035 | 6 | 3 | 2357.143 | 4 |
| 1036 | 4 | 3 | 2357.143 | 2 |
| 1037 | 7 | 0 | 2314.286 | 0 |

All six threshold crossings end with generic guard messages showing RPM 2357.
Overspeed is consistent with those records. Other simultaneous triggers cannot
be ruled out. Seven sessions without a crossing include short stops. The sample
does not prove a lower underlying risk or isolate a causal effect of PI gains.

### V10.3.7 trace index

| Suffix | Final recorded s | Status interpretation |
|---|---:|---|
| 1117503019 | 20.551870 | Explicit deadline |
| 1598464128 | 20.548030 | Explicit deadline |
| 910191602 | 20.532445 | Explicit deadline |
| 1675632413 | 20.574075 | Combined deadline/stale label near limit |
| 1154899768 | 4.268232 | Combined label, early |
| 982119942 | 4.915708 | Combined label, early |
| 531861672 | 1.811504 | Operator RB off |

All seven linked records have `operator_confirmed=false` and zero no-exit marks.
**No confirmed exits and no confirmed failures.** The final timestamps include
cleanup. They cannot establish exact powered time. A delta measured after cleanup
cannot attribute the delay to a sensor, computation, logging or scheduling.

Pair ON and OFF by session and pulse and subtract `call_return_s`. Nine complete
pairs span four sessions. Eight cap endings lasted **1058.823–1134.705 ms** despite
a nominal 1000 ms cap. One release ended at 649.460 ms. Command intervals include
scheduling and communication latency. They do not measure physical transit time.

Four earlier confirmed one-exit records have `last_command_ms` of 1015.868,
1552.363, 2481.858 (1035) and 1068.015 (1036). One confirmed zero-exit record
has 1973.339 ms (1036). One 1035 issue record reports −1, an unknown sentinel.
The durations overlap. A confirmed exit can coexist with a guard shutdown.
Neither a minimum successful duration nor an optimal cap follows from these data.

## Replaying the two three-parameter models

14 FlywheelID logs include 12 duration completions and two release/STOP aborts.
Use positive-duty rows only, initialize from the first retained RPM and propagate
using the current row's duty × battery over the preceding interval. This is a
fixed-parameter comparison using the recurrence in [fit_model.py](../analysis/fit_model.py).
Report the arithmetic mean of per-run RMSEs and the square root of pooled squared
error divided by total samples, both in RPM. Include the initialized row in each.

| Cohort | Original mean / pooled | Reported retrospective mean / pooled |
|---|---:|---:|
| All 14 | 31.886 / 36.663 | 34.073 / 37.913 |
| Completed 12 | 31.090 / 36.661 | 34.609 / 39.643 |

The supplied 37.93 → 34.61 improvement is **unreproduced**. Similar values can
occur under different cohorts and weighting. These comparisons do not establish
how the original report was calculated. Obtain its script, precision, voltage
alignment and train/test split. This replay is neither a refit nor a held-out test.

## Other evidence

The five Rapid summaries contain two duration completions, two double-initialization
aborts and one battery/standstill abort. See [pose lifecycle notes](../QUICK_START.txt).
Duration completion alone cannot certify move accuracy. Five PoseCal logs exist,
but [ground truth](../analysis/ground_truth.csv) and [team worksheet](../Guides/GroundTruth.csv)
have headers only. [Candidate output](../analysis/current_candidates.json) has null
pose and flywheel entries. Keep earlier fitted artifacts separate.
