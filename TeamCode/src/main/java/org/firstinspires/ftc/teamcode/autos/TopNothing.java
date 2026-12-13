package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Starts at TopPark's start position, facing 270 degrees, and does nothing. The pose is still
 * saved at the end, so TeleOp begins from the right place.
 */
@Autonomous(name = "TopNothing", group = "Autonomous")
public class TopNothing extends TopPark {
    @Override
    protected Pose startPose() {
        Pose parkStart = super.startPose();
        return new Pose(parkStart.x(), parkStart.y(), Math.toRadians(270));
    }

    @Override
    public Command autoRoutine() {
        return instant(() -> { });
    }
}
