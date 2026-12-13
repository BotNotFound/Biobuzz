package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "TopPark", group = "Autonomous")
public class TopPark extends PathAuto {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59, 133.9509, 90);
    private final Pose parkPath = poseFactory.of(14.1936, 119.3296, 270);
    private final Pose parkPathControl1 = poseFactory.of(76.3131, 103.6263, 0);

    /** Where the robot starts. Subclasses (the Nothing autos) can change it. */
    @Override
    protected Pose startPose() {
        return start;
    }

    // Autonomous routine
    @Override
    public Command autoRoutine() {
        return sequential(
            routines.turretForward(),
            follow(follower, parkPath())
        );
    }

    public Path parkPath() {
        return Paths.curve(start, parkPathControl1, parkPath).constant(parkPath);
    }
}
