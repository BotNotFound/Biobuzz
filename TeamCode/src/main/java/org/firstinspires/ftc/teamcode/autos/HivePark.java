package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.commands.AutoRoutines;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.PoseSync;

@Autonomous(name = "HivePark", group = "Autonomous")
public class HivePark extends LinearOpMode {

    private Follower follower;
    private AutoRoutines routines;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(58.6083, 8.0208, 90);
    private final Pose parkPath = poseFactory.of(13.2143, 94.457, 90);
    private final Pose parkPathControl1 = poseFactory.of(13.8377, 36.2547, 0);

    /** Where the robot starts. Subclasses (the Nothing autos) can change it. */
    protected Pose startPose() {
        return start;
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
            routines.turretForward(),
            follow(follower, parkPath())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        routines = new AutoRoutines(new Intake(hardwareMap), new Transfer(hardwareMap),
                new Shooter(hardwareMap), new Turret(hardwareMap));
        boolean poseSet = PoseSync.apply(follower, startPose());
        telemetry.addData("start pose set", poseSet ? "yes" : "NO - Pinpoint did not accept it");
        telemetry.update();
        // Saved every loop (not only after it), so TeleOp gets the latest pose however the auto
        // ends: stopped early, timed out, or interrupted mid-loop.
        OpModeStorage.autonomousEndPose = follower.pose();

        // The finally block is this LinearOpMode's stop handler: it runs however the auto ends
        // (STOP pressed, timer, or an exception while stopping) and saves the pose for TeleOp.
        try {
            waitForStart();
            // Re-apply at start: the Pinpoint may have dropped or lost it during init.
            PoseSync.apply(follower, startPose());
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

    public Path parkPath() {
        return Paths.curve(start, parkPathControl1, parkPath).constant(parkPath);
    }
}
