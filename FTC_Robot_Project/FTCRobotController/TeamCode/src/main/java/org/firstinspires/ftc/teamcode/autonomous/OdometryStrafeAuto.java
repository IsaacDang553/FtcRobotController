package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** Strafes left while maintaining the starting heading. */
@Autonomous(name = "Robot - Odometry Strafe Test", group = "Odometry")
public final class OdometryStrafeAuto extends OdometryDistanceAuto {
    public OdometryStrafeAuto() {
        super(Direction.LEFT);
    }
}
