package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.Scheduler.schedule;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.commands.AutoRoutines;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.PoseSync;

/**
 * Base for the path autos, as an iterative OpMode (init / start / loop / stop) rather than a
 * LinearOpMode, so saving the pose for TeleOp happens in a real stop() the SDK always calls.
 * Subclasses give the start pose and the routine.
 */
public abstract class PathAuto extends OpMode {
    protected Follower follower;
    protected AutoRoutines routines;
    private boolean startPoseSet = false;

    /** Where the robot starts. */
    protected abstract Pose startPose();

    /** What the auto does after START. */
    public abstract Command autoRoutine();

    @Override
    public void init() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        routines = new AutoRoutines(new Intake(hardwareMap), new Transfer(hardwareMap),
                new Shooter(hardwareMap), new Turret(hardwareMap));
        startPoseSet = PoseSync.apply(follower, startPose());
        OpModeStorage.remember(follower.pose());
    }

    @Override
    public void init_loop() {
        follower.update();
        OpModeStorage.remember(follower.pose());
        telemetry.addData("start pose set", startPoseSet ? "yes" : "NO - Pinpoint did not accept it");
        addPoseTelemetry();
        telemetry.update();
    }

    @Override
    public void start() {
        // Re-apply at start: the Pinpoint may have dropped or lost it during init.
        PoseSync.apply(follower, startPose());
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        OpModeStorage.remember(follower.pose());
        Scheduler.execute();

        addPoseTelemetry();
        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        if (follower != null) {
            OpModeStorage.persist(follower.pose());
        }
    }

    private void addPoseTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading (deg)", Math.toDegrees(pose.heading()));
    }
}
