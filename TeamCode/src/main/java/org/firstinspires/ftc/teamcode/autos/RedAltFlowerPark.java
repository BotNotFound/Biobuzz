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

@Autonomous(name = "RedAltFlowerPark", group = "Autonomous")
public class RedAltFlowerPark extends LinearOpMode {

    private Follower follower;
    private AutoRoutines routines;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final boolean blue;
    private final Pose start;
    private final Pose parkPath;
    private final Pose parkPathControl1;

    public RedAltFlowerPark() {
        this(false);
    }

    /** Use blue = true for the Blue alliance: every pose is mirrored across the field. */
    protected RedAltFlowerPark(boolean blue) {
        this.blue = blue;
        start = p(59, 133.9509, 90);
        parkPath = p(14.1936, 119.3296, 270);
        parkPathControl1 = p(76.3131, 103.6263, 0);
    }

    private Pose p(double x, double y, double headingDegrees) {
        Pose pose = poseFactory.of(x, y, headingDegrees);
        return blue ? FieldGeometry.mirror(pose) : pose;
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

    public Path parkPath() {
        return Paths.curve(start, parkPathControl1, parkPath).constant(parkPath);
    }
}
