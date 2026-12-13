package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Starts at LeftPark's start position, facing 0 degrees, and does nothing. The pose is still
 * saved at the end, so TeleOp begins from the right place.
 */
@Autonomous(name = "LeftNothing", group = "Autonomous")
public class LeftNothing extends LeftPark {
    @Override
    protected Pose startPose() {
        Pose parkStart = super.startPose();
        return new Pose(parkStart.x(), parkStart.y(), Math.toRadians(0));
    }

    @Override
    public Command autoRoutine() {
        return instant(() -> { });
    }
}
