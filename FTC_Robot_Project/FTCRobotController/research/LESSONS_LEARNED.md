# Lessons from the evidence

[Notebook](CURRENT_STATE.md) · [Trace index](EXPERIMENTAL_FINDINGS.md)

1. **A shutdown label can discard causal information.** V10.3.7 used the same text
   at 4.268 s and 20.574 s. Preserve the clock, phase, measured delay, threshold
   and cleanup result. A watchdog can catch a delayed return without preventing it.
2. **A command is not an observation.** Nine ON/OFF pairs and no confirmed outcomes
   do not establish nine failures. Count commands, marks and physical outcomes separately.
   An exit can occur before a later safety shutdown.
3. **A setpoint is not an elapsed measurement.** The 1000 ms cap ended later in the
   command timestamps. Observe both call boundaries and distinguish them from contact time.
4. **Repeating a sample does not add a trial.** Adjacent encoder values and shutdown
   snapshots are correlated. Different weighting can reverse a model comparison.
   Preserve grouping, abort policy and measurement timing with every metric.
5. **A working subsystem does not validate integration.** Pose reset, concurrent
   demand and operator timing can invalidate otherwise successful stationary work.
6. **Recovery is part of the experiment.** Git history omitted untracked development,
   and an older sync missed logs. Keep manifests, original files, rollback artifacts
   and separate synthetic outputs. Do not count nested exports twice.
7. **A zero velocity reading gives no temperature estimate.** Record elapsed off time
   and operator confirmation independently. Leave temperature unknown.
