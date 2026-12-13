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

@Autonomous(name = "AltFlowerShoot", group = "Autonomous")
public class AltFlowerShoot extends LinearOpMode {

    private Follower follower;
    private AutoRoutines routines;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.3419, 133.3633, 90);
    private final Pose park = poseFactory.of(59.3, 133.4, 270);
    private final Pose hiveStart = poseFactory.of(59.3, 133.4, 270);
    private final Pose hive = poseFactory.of(58.2061, 8.4554, 90);
    private final Pose hiveControl1 = poseFactory.of(66.2494, 95.2799, 0);
    private final Pose hiveControl2 = poseFactory.of(0, 138.353, 0);
    private final Pose hiveControl3 = poseFactory.of(29.0845, 53.6075, 0);
    private final Pose hiveControl4 = poseFactory.of(28.1111, 15.0803, 0);
    private final Pose collectionStart = poseFactory.of(58.2061, 8.4554, 90);
    private final Pose collection = poseFactory.of(20.8524, 7.8923, 180);
    private final Pose collectionControl1 = poseFactory.of(16.5795, 30.9668, 0);
    private final Pose ball1 = poseFactory.of(17, 8, 180);
    private final Pose ball2 = poseFactory.of(14, 8, 180);
    private final Pose ball3 = poseFactory.of(11, 8, 180);
    private final Pose ball4 = poseFactory.of(9, 8, 180);
    private final Pose halfHiveStart = poseFactory.of(9, 8, 180);
    private final Pose halfHive = poseFactory.of(57.8866, 119.2292, 270);
    private final Pose halfHiveControl1 = poseFactory.of(37.6849, 77.6536, 0);
    private final Pose halfHiveControl2 = poseFactory.of(0, 118.624, 0);
    private final Pose park_2 = poseFactory.of(14.5702, 120.1625, 270);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
            routines.turretForward(),
            routines.shootCycle(
                sequential(follow(follower, park()), follow(follower, hive())), 0),
            routines.collect(sequential(
                follow(follower, collection()),
                follow(follower, ball1()), routines.ballWait(),
                follow(follower, ball2()), routines.ballWait(),
                follow(follower, ball3()), routines.ballWait(),
                follow(follower, ball4()), routines.ballWait()
            )),
            routines.shootCycle(
                parallel(routines.turretBack(), follow(follower, halfHive())), 0),
            follow(follower, park_2())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        routines = new AutoRoutines(new Intake(hardwareMap), new Transfer(hardwareMap),
                new Shooter(hardwareMap), new Turret(hardwareMap));
        boolean poseSet = PoseSync.apply(follower, start);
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

    public Path park() {
        return Paths.line(start, park).constant(park);
    }

    public Path hive() {
        return Paths.curve(hiveStart, hiveControl1, hiveControl2, hiveControl3, hiveControl4, hive).linear(hiveStart, hive);
    }

    public Path collection() {
        return Paths.curve(collectionStart, collectionControl1, collection).linear(collectionStart, collection);
    }

    public Path ball1() {
        return Paths.line(collection, ball1).constant(ball1);
    }

    public Path ball2() {
        return Paths.line(ball1, ball2).constant(ball2);
    }

    public Path ball3() {
        return Paths.line(ball2, ball3).constant(ball3);
    }

    public Path ball4() {
        return Paths.line(ball3, ball4).constant(ball4);
    }

    public Path halfHive() {
        return Paths.curve(halfHiveStart, halfHiveControl1, halfHiveControl2, halfHive).linear(halfHiveStart, halfHive);
    }

    public Path park_2() {
        return Paths.line(halfHive, park_2).constant(park_2);
    }
}
