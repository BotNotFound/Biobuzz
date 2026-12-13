package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "SmallPark", group = "Autonomous")
public class SmallPark extends PathAuto {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(5.6671, 133.7343, 0);
    private final Pose path1 = poseFactory.of(12.326, 120.6062, 0);

    /** Where the robot starts. Subclasses (the Nothing autos) can change it. */
    @Override
    protected Pose startPose() {
        return start;
    }

    // Autonomous routine
    @Override
    public Command autoRoutine() {
        return sequential(
            follow(follower, path1())
        );
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }
}
