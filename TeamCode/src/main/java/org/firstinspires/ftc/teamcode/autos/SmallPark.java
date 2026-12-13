package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.PoseSync;

@Autonomous(name = "SmallPark", group = "Autonomous")
public class SmallPark extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(5.6671, 133.7343, 0);
    private final Pose path1 = poseFactory.of(12.326, 120.6062, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
            follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        boolean poseSet = PoseSync.apply(follower, start);
        telemetry.addData("start pose set", poseSet ? "yes" : "NO - Pinpoint did not accept it");
        telemetry.update();
        OpModeStorage.autonomousEndPose = follower.pose();

        // The finally block is this LinearOpMode's stop handler: it saves the pose for TeleOp
        // however the auto ends.
        try {
            waitForStart();
            // Re-apply at start: the Pinpoint may have dropped or lost it during init.
            PoseSync.apply(follower, start);
            schedule(autoRoutine());

            while (opModeIsActive()) {
                follower.update();
                OpModeStorage.autonomousEndPose = follower.pose();
                Scheduler.execute();

                telemetry.addData("x", follower.pose().x());
                telemetry.addData("y", follower.pose().y());
                telemetry.addData("heading", follower.pose().heading());

                if (follower.currentPath() != null) {
                    telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                    telemetry.addData("Path number", follower.pathIndex());
                }

                telemetry.update();
            }
        } finally {
            OpModeStorage.autonomousEndPose = follower.pose();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).linear(start, path1);
    }
}
