# Engineering priorities

**Paused.** Repository maintenance does not reopen hardware work. [Detailed handoff](FTC_Robot_Project/FTCRobotController/research/laboratory/CHECKLIST.md) · [Longer research program](FTC_Robot_Project/FTCRobotController/research/ROADMAP.md)

1. Review the latest hosted checks and release requirements. Keep dataset publication subject to separate permission. Retain separate private backups off the workstation.
2. When development resumes, finish simulated scheduling, buffer overflow, watchdog and cleanup tests before integrating a hardware adapter. Validate CSV linkage through the reader and studio. A successful APK build alone cannot validate the runner.
3. Require design review of clearance, travel, current and stop margins. Keep candidate direction and coupled trials locked until approved. No powered tests on an unconfirmed replacement transfer.
4. Only with separate authorization, check unloaded timing, voltage, current, zero output, measured standstill, operator-confirmed cooldown and complete logs. Preserve aborts. Review before any loaded trials.
5. Freeze models and evaluation criteria before collecting independent sessions. Compare shadow predictions with synchronized independent evidence. Keep the deployed PI controller in sole command. Investigate delays and model mismatch before gain changes.
