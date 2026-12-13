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
import org.firstinspires.ftc.teamcode.util.FieldGeometry;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

@Autonomous(name = "RedAltFlowerShoot", group = "Autonomous")
public class RedAltFlowerShoot extends LinearOpMode {

    private Follower follower;
    private AutoRoutines routines;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final boolean blue;
    private final Pose start;
    private final Pose park;
    private final Pose hiveStart;
    private final Pose hive;
    private final Pose hiveControl1;
    private final Pose hiveControl2;
    private final Pose hiveControl3;
    private final Pose hiveControl4;
    private final Pose collectionStart;
    private final Pose collection;
    private final Pose collectionControl1;
    private final Pose ball1;
    private final Pose ball2;
    private final Pose ball3;
    private final Pose ball4;
    private final Pose halfHiveStart;
    private final Pose halfHive;
    private final Pose halfHiveControl1;
    private final Pose halfHiveControl2;
    private final Pose park_2;

    public RedAltFlowerShoot() {
        this(false);
    }

    /** Use blue = true for the Blue alliance: every pose is mirrored across the field. */
    protected RedAltFlowerShoot(boolean blue) {
        this.blue = blue;
        start = p(59.3419, 133.3633, 90);
        park = p(59.3, 133.4, 270);
        hiveStart = p(59.3, 133.4, 270);
        hive = p(58.2061, 8.4554, 90);
        hiveControl1 = p(66.2494, 95.2799, 0);
        hiveControl2 = p(0, 138.353, 0);
        hiveControl3 = p(29.0845, 53.6075, 0);
        hiveControl4 = p(28.1111, 15.0803, 0);
        collectionStart = p(58.2061, 8.4554, 90);
        collection = p(20.8524, 7.8923, 180);
        collectionControl1 = p(16.5795, 30.9668, 0);
        ball1 = p(17, 8, 180);
        ball2 = p(14, 8, 180);
        ball3 = p(11, 8, 180);
        ball4 = p(9, 8, 180);
        halfHiveStart = p(9, 8, 180);
        halfHive = p(57.8866, 119.2292, 270);
        halfHiveControl1 = p(37.6849, 77.6536, 0);
        halfHiveControl2 = p(0, 118.624, 0);
        park_2 = p(14.5702, 120.1625, 270);
    }

    private Pose p(double x, double y, double headingDegrees) {
        Pose pose = poseFactory.of(x, y, headingDegrees);
        return blue ? FieldGeometry.mirror(pose) : pose;
    }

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
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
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

        OpModeStorage.autonomousEndPose = follower.pose();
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
