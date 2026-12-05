# Hive automatic RPM and faster velocity hold

This updates **Hive - Aim and Shoot**. It predicts a stationary shot's RPM from
camera-measured horizontal range, target height and opening approach angle,
anchored to your successful 2,250 RPM wall shot. More operator-confirmed makes
add empirical corrections. A single known shot seeds a model; it does not
establish reliable scoring from every position.

## Install

The main README describes installing this complete TeamCode module. The Hive
runtime and initial settings files are included here. Preserve your measured
local HiveAimSettings.java camera/launcher mount values when replacing code.

## Measure the launch angle with a protractor

1. Power off and put the robot on a level floor.
2. View the shooter directly from its side. Hold the protractor in that vertical
   plane with its center at the ball exit.
3. Keep the zero-degree baseline horizontal, pointing toward the Hive.
4. Put a straight ruler along the final straight section of the ball guide and
   read its upward angle. On a curved exit, use the tangent: the straight line
   continuing the curve at the point of release.
5. Use the scale whose zero is on the direction the ball travels. A 40/140
   pair of readings means 40 degrees above horizontal for an upward shot.
6. Measure floor to the ball's center at release for the release height.

This measures the nominal exit path. Wheel/guide compression and spin can make
the actual path differ. A side-view slow-motion video can check the initial
direction. The wheel axle or motor housing angle is not the launch angle.

## Configure the new HiveShotSettings.java

- **LAUNCH_ANGLE_DEG**: your measured exit angle above horizontal. Starts NaN
  because no measured angle has been supplied; automatic ballistics requires it.
- **LAUNCHER_HEIGHT_INCHES**: floor to ball center at release. Set this if using
  the nominal target height.
- **CAMERA_UP_FROM_LAUNCHER**: optional measured lens height minus ball-release
  height, positive if the lens is higher. When finite, camera elevation supplies
  the target height difference instead of the nominal-height fallback.
- **NOMINAL_TARGET_HEIGHT_INCHES**: 60.5 inches is a nominal opening-center
  estimate from the upright opening dimensions. A measured lens-to-release
  offset and correctly calibrated camera are preferred for live height estimates.
- **AUTO_RPM**: true initially. Manual RPM remains available even while the
  required launch measurements or the first successful anchor are missing.

Keep the measured camera position/yaw/pitch and launcher horizontal offsets in
**HiveAimSettings.java**. Camera and launcher face the same direction, as you
confirmed. The camera must be level side-to-side. Configure the correct camera
name and keep its lens calibration matched to the 640 x 480 resolution.

## Establish the 2250 RPM wall anchor

1. Return to the actual position and heading where 2,250 RPM successfully scored.
   Select the correct alliance during INIT, then START.
2. Before the first anchor, X can spin the known base RPM while automatic
   shooting remains blocked. Confirm the shot still works with the current
   balls, shooter and camera mount.
3. Turn the wheel off with B, release LB, leave the robot aimed at that successful
   shot, and press Y. The program records range, height, side angle, RPM and a
   small yaw correction. Look for **Wall-shot anchor saved**.
4. Press X to spin and hold LB to aim. AUTO now updates the requested RPM as the
   measured shot geometry changes. Driver-controlled movement stays manual.

The initial calibration uses a new properties file because the old reference
format did not contain the launch geometry needed for ballistics. Old files
and FlywheelTuning.csv are preserved.

## Controls, Gamepad 1

| Control | Action |
|---|---|
| INIT D-pad left / right | BLUE / RED alliance. |
| Sticks; hold RB | Manual driving/turning; slow driving. Right-stick turn overrides aim. |
| Hold LB | Adjust chassis heading to aim the launcher at the opening. |
| X / B | Toggle flywheel / stop flywheel and optional feeder. |
| Click right stick while wheel is off | Toggle AUTO and MANUAL RPM. |
| D-pad up / down | In AUTO after calibration, trim the predicted RPM by +/-25. Before the first anchor or in MANUAL, adjust the selected manual RPM by +/-25. Changes wait while a feeder cycle is active. |
| Y with wheel off, LB released, robot stopped | Record the current location/RPM as a known successful shot. First point anchors the model; later points improve it. |
| A when ready | One configured pusher cycle; otherwise a manual-shot mark. |
| BACK or DS STOP | Stop and exit. |

Use Y only after observing successful shots at the selected RPM, preferably
several consistent makes. It is an operator confirmation, not camera-detected
scoring. A nearby duplicate replaces the earlier point; other calibration
points remain saved. There can be up to 64 points per CELL.

## What the calculation does

For horizontal range d, target height above release h, fixed exit angle theta,
and gravity g, the initial ideal speed is:

v^2 = g*d^2 / (2*cos(theta)^2 * (d*tan(theta)-h))

The known shot fixes the RPM-to-ideal-speed scale. More successful points blend
measured corrections according to distance, height and signed side angle.
There is no assumption that RPM must rise monotonically at every distance:
very close elevated targets can require more speed or be unreachable at the
fixed exit angle.

The side angle is the approach to the CELL opening, obtained from the cluster's
3D width axis. It is separate from robot heading error and the vertical launch
angle. A sideways position changes the true range and the apparent opening
width. The code does not multiply RPM by an arbitrary inverse-cosine yaw factor.
It instead reduces available opening clearance and tightens the heading
requirement for oblique/long shots. Initial side-angle limit is +/-60 degrees.

Predictions use an ideal point-mass path plus learned corrections. Air drag,
ball spin, compression, nonspherical balls, collisions with the lip/interior and
camera errors are not fully modeled. The displayed flight time and entry angle
are ideal-model estimates. Some positions are geometrically unreachable or
exceed the motor's achievable speed. Those shots are blocked; RPM is not silently
clamped to a wrong trajectory.

Calibration gains can transfer to another CELL with the same launcher and ball,
but an untested CELL is still labelled MODEL. Each CELL retains its own confirmed
points, and an exact local point takes priority over a matching point elsewhere.

## Faster spin-up and hold

- The Hive program now requests the chosen velocity immediately. It removes
  the previous 1,000 RPM/second software ramp that took 2.25 seconds to request
  2,250 RPM. The Hub's velocity loop still determines actual motor output.
- RPM can pre-spin from a fresh feasible pose while target/heading settle.
- While moving, the target is filtered and rounded to 5 RPM. Once stopped,
  changes within 10 RPM are held so camera noise does not restart settling.
- During a feeder cycle, the shot's target stays fixed. The existing bounded
  recovery assist is enabled in Hive mode: up to 100 extra RPM for up to 0.12 s,
  ending earlier when actual speed recovers. Existing AdvancedSettings values
  still define the assist's limits.
- Actual encoder speed must still settle in the original readiness band for
  the original 0.22 seconds. Actual speed also must match the current model's
  RPM band, not only the held command. No unmeasured PIDF gains were substituted.
- A short camera dropout holds the last automatic RPM for up to 0.30 s. Feeding
  permission is removed immediately when vision readiness is lost. A longer
  loss stops the automatic RPM request. Manual mode can hold RPM without tags.

The motor still has real acceleration and torque limits. The instant request
does not mean instant physical RPM. Tune Hub PIDF using the recorded response
if physical overshoot or oscillation remains. Correct motor type/encoder scale,
motor gearing, battery condition and mechanical loading still matter.

## Readiness and the next shooting tests

Shot telemetry distinguishes:

- **KNOWN READY**: near a stored successful point on this CELL.
- **MODEL READY**: sensors and controller meet the checks at a predicted point.
  It means ready for a test shot, not a verified success probability.
- **TUNING READY**: an operator RPM trim is being tested.
- **MANUAL READY**: operator-selected RPM, with vision/aim/motion checks.

All require a fresh stable upright-looking alliance CELL, centered heading,
stationary chassis, feasible opening geometry and settled measured RPM. The
transfer remains disabled unless you commission the existing servo pusher.
Automatic intake, continuous triples and firing while driving are not added.

After the wall anchor, test one closer and one farther position, then left and
right positions. At each one, try single shots, use +/-25 RPM trim as needed,
and save with Y only after consistent makes. More than one calibration point
is needed to establish reliable performance over an area. Retest with the actual
basket after home tuning.

## Data and validation

FIRST/data/HiveAdaptiveCalibration.properties stores the measured successful
points with a geometry fingerprint. Changing launch angle, height/mount values
or camera resolution invalidates reuse so the points must be collected again.
Physically moving a mount without updating its settings still requires new
calibration.

FIRST/data/HiveAdaptiveShots.csv logs model source, geometry, predicted/commanded
and actual RPM, operator trim, heading tolerance, ideal flight estimates,
readiness, motion, battery/current and calibration events. It does not infer
makes. Original logs remain intact.

All 70 TeamCode Java sources compile against the supplied SDK dependencies.
262 simulated assertions cover unequal-height trajectory intersections,
calibration reproduction, learned signed side corrections, geometry limits,
camera pitch and approach angle, immediate velocity requests, noise-resistant
settling, dropout behavior, stored point persistence, cross-CELL labeling,
normal feed recovery, cancellation and log columns. These checks do not verify
the actual camera pixels, actual ball trajectories or scoring percentage.

References:
- [Projectile motion, including unequal launch/target heights](https://openstax.org/books/university-physics-volume-1/pages/4-3-projectile-motion)
- [FTC motor modes and velocity control](https://ftc-docs.firstinspires.org/en/latest/tech_tips/tech-tips/tech-tip-motor-modes/tech-tip-motor-modes.html)
- [FTC PIDF configuration](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pidf_coefficients/pidf-coefficients.html)
- [Official BIOBUZZ dimensions and field resources](https://ftc-resources.firstinspires.org/ftc/field)
