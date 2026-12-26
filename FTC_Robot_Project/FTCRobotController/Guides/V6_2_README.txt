V6.2 — Adaptive Translation Controller (experimental)
Based on V6_Field_Odometry.zip and V6_1_Forward_Power_Patch.zip.

INSTALL: Back up the current working TeamCode. Merge these three source files into
TeamCode/src/main/java/org/firstinspires/ftc/teamcode/:
  ADD AdaptiveTranslation.java
  REPLACE OdometryMotion.java
  REPLACE OdometryBlocks.java
The other four V6 source files remain installed and unchanged.
Requires the rest of V6 to already be installed. V6.1 need not be installed first.
Build and deploy the complete Android Studio FTC project. Refresh Blocks if needed.
Existing exported Blocks signatures and field coordinates are unchanged.

CONTROLLER:
  Direction-dependent floor: 0.18 axial, 0.24 lateral, smoothly interpolated
  using the actual robot-frame command direction (includes cross-track correction).
  Voltage scale: clamp(12.5 / measuredVolts, 0.90, 1.15); invalid readings use 1.
  Existing proportional distance demand, then max(floor, proportional) + boost,
  times voltage scale. The existing ramp, cruise cap and mecanum wheel cap apply.
  Every ~0.30 s, observe along-track speed. Only within 0.75–6 in remaining,
  with prior translation >= 10% and below the requested limit, and speed between
  -0.10 and 0.60 in/s, add 2 percentage points (maximum 6 before voltage scaling).
  Decay boost at >=1 in/s, outside recovery region, or within 0.75 in.
  Speed-aware brake margin adds a bounded estimate v^2/(2*60) in, maximum 0.25 in,
  also keeping total margin <= 0.70 in. This is deliberately conservative.
  Boost is reset on each move. This is not a learned motor model or full kS/kV/kA.
  Apply to individual relative and absolute translation Blocks only, including
  legacy mode. All turn tuning, endpoint trim, joined/rounded paths, flywheel,
  localization, progress watchdog, wrong-direction/off-course checks, timeouts,
  and final stopping logic remain unchanged. No watchdog extension or bypass.
  A jam can still trigger bounded compensation before the original watchdog;
  use clear space, keep hands off during motion, stop immediately if unexpected.
  A low user-set power limit can prevent compensation; never increase it silently.

FIRST TEST (clear floor, tape mark, no person near moving robot):
  initializeOdometry(0,0,0) -> if true, driveForward(12,0.35).
  Stop at any false. Repeat three times from same physical origin; restart OpMode
  between trials. Compare physical and reported distance. Do not reset pose midrun.
  Desired: Complete, measured along error <=0.75 in, physical error <=0.75 in,
  off-line small, heading stable; no unexpected movement. These are test goals.
  Telemetry V6.2 Hub yaw confirms deployment; record final Pose, Along/off line,
  peak wheel command, approach voltage/speed, requested/applied, boost/peak, brake
  margin. Approach telemetry retains most recent approach samples, NOT live power
  after motors stop. Voltage scale acts before caps; requested may exceed cap.
  If successful, test backward 12 in, left/right 12 in, diagonals, then 48 in.
  Only after those pass, run the original V6 triangular field navigation test.
  If still aborted or overshoots, send telemetry and physical distance. Do not
  disable the progress check or tune odometry until distance error is verified.

VALIDATION: Java 8 source/target compatibility check against archived SDK/TeamCode
classes and temporary Road Runner API stubs. 21 existing geometry assertions and
148 compensation/recovery/wheel cap assertions passed (no actual hardware model).
Not a full Gradle build or physical test. Direction floors, voltage reference,
recovery gains and braking deceleration are provisional estimates, not measured.
