V10.3.4 — Simple Shot Lab (RB DIRECT START)
==========================================
Back up current source. If V10.3.3 installed, replace TWO files:
  teamcode/ShotCalibrationLab.java
  teamcode/advanced/ShotCalibrationRoutine.java
If unsure of version, merge all included TeamCode Java files in matching packages.
Requires existing AdvancedSettings. Rebuild/deploy; select V10.3.4 - Simple Shot Lab.

NO Y TO ARM. Gamepad 1, INIT, START, release all buttons. Stage 1 displays an
approved metered cap (default 1000 ms, NOT measured shot duration). Verify this
cap with builder/mentor; lower with D-pad DOWN if needed. Stationary, guarded
robot, safe target/backstop, verified mechanism ratings and ball path. Intake is
OFF; only launch1 and transfer are controlled. Do not proceed if intake required.
1. Load ONE ball with all mechanisms stopped. Hold RB directly to start.
2. Wait for READY, keep RB held, then hold A until ball exits; release A immediately.
   A must be a fresh press AFTER readiness. The cap also ends the metered pulse.
3. Keep RB held until recovery completes; release RB at observation screen.
4. A confirms ALL expected exits only if observed. Otherwise UP/DOWN enters actual
   exits (unknown initially); LEFT/RIGHT enters hits if known; X marks issue. Y saves.
5. Wait for full stop/cooldown before reloading. Stage 2 displays measured pulse
   candidate rounded to 10 ms. Review it, load ONE ball, hold RB directly and
   tap A once when READY. Record observations as above.
6. Stage 3: THREE staged balls, same confirmed timing; hold RB, wait READY, tap A
   once to start automatic sequence, record actual outcomes.
7. Export with R3 in Robot Laboratory. Send one LabExport ZIP; input attempts,
   preflight refusals, samples, events and observations use FlywheelLab prefix.

D-pad UP/DOWN adjusts cap or candidate; LEFT/RIGHT distance in stage 1 (0 unknown),
LB coarse. No extra Y arming. RB release/BACK aborts powered test. A never feeds
before measured RPM readiness. New RB press required after each attempt; holding
RB through START or after a refusal never causes automatic restart. Correct safe
preflight refusals, release RB and retry. Genuine powered failures or incorrect/
unknown observation lock and must be exported; no bypass. The UI shows exact
startup blocker, live input state, battery and RB count. If startup still fails,
export the new input and setup logs. 12.4–16 V start battery and 20.5 s session
limit retained; no motor power, controller gains, sensor gate or current guard
changed. Full physical stop and cooldown required independently of telemetry.

Compatibility compilation with archived SDK and project settings class passed.
155648 deterministic checks passed (34986 UI/parameter checks, 800 progression,
119862 scheduler). Not full Gradle build or hardware validation. Previous readmes
are reference only; follow this guide for controls.
