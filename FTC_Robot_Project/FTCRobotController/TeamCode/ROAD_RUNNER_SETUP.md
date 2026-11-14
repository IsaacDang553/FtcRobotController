# Road Runner in this merged module

Start with START_HERE.md for replacement installation. Your uploaded module's
build.gradle, road-runner-teamcode.gradle, resources, annotation processor and
upstream license are retained. This ZIP replaces only TeamCode inside your
existing FTC project, not the project-level Gradle files.

The existing module declares:

| Dependency | Version |
| --- | --- |
| Road Runner FTC integration | 0.1.25 |
| Road Runner core | 1.0.1 |
| Road Runner actions | 1.0.1 |
| FTC Dashboard | 0.5.1 |

Keep the existing Road Runner repository configuration in the parent project.
The module's compatibility script is retained in case the parent project
already applies it. No extra helper class or dependency install is needed for
the merged diagnostics. Sync Gradle after replacing TeamCode.

MecanumDrive, Localizer, Drawing, the message classes and alternate localizer
sources stay in their existing packages. The selected DriveLocalizer uses the
four drive encoders and the hub IMU. The two pod, Pinpoint and OTOS localizers
are support options and are not selected by this merge.

## Tuning order

1. Match the motor assignments, directions and movement mixing to the working
   Blocks TeleOp. Verify the IMU's physical rotation sign.
2. tuning/ForwardPushTest.java: Robot - Forward IMU Test V2, a powered timed
   measurement with deltas and IMU heading hold. It is not a manual push test.
3. tuning/LateralPushTest.java: Robot - Strafe IMU Test V6, a powered timed
   sideways measurement. Encoder forward drift is reported but is not fed back.
4. Enable AngularRampLogger after the distance scales are verified.
5. Enable ManualFeedforwardTuner after angular ramp analysis, then tune feedback
   with ManualFeedbackTuner. Validate with LocalizationTest and SplineTest.
6. Enable an autonomous preview only when ready to inspect the planned routine.
   Its hardware mode still requires its separate configuration gates and tuning.

Forward scale = measured forward inches / mean signed forward ticks.
Lateral scale = measured sideways inches / direction-adjusted lateral ticks.
Use a straight, repeatable measurement before saving a scale in MecanumDrive.
The reported 11 inches / 436.75 ticks gives a provisional 0.02518603 in/tick;
this merge does not automatically apply that single-run value.

Later tuners are hidden with @Disabled. Remove that annotation in the individual
file, rebuild and deploy to enable it. The full TuningOpModes suite can stay
disabled. See docs/PROGRAMS.md for the complete menu inventory.

The upload's earlier installation guide is retained under reference/previous_documents.
Its manual-push and merge-overlay instructions are superseded by these files.

Official technical references:

- https://rr.brott.dev/docs/v1-0/tuning/
- https://rr.brott.dev/docs/v1-0/installation/
- https://ftc-docs.firstinspires.org/en/latest/programming_resources/imu/imu.html
