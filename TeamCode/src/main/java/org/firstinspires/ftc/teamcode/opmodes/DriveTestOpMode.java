package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotContainer;

// Same controls as Teleop, plus makeshift drivetrain tuning aids:
//   Driver A: reset pose to (0, 0, 0) so heading/field-centric can be re-zeroed
//   Driver B: reset the max-speed readout
// Telemetry shows pose, measured speed (from pose deltas) and the top speed seen.
@TeleOp(name = "Drive Test", group = "Test")
public class DriveTestOpMode extends OpMode {

    private RobotContainer robot;

    private Pose lastPose;
    private long lastNanos;
    private double speed;        // in/s
    private double turnRate;     // deg/s
    private double maxSpeed;
    private double maxTurnRate;
    private boolean lastA, lastB;

    @Override
    public void init() {
        robot = new RobotContainer(hardwareMap, gamepad1, gamepad2);
        telemetry.addLine("Drive Test: normal controls.");
        telemetry.addLine("Driver A = reset pose, B = reset max readouts.");
    }

    @Override
    public void start() {
        // Always start from a known pose instead of the stored autonomous pose.
        robot.follower().setPose(new Pose(0, 0, 0));
        lastPose = robot.follower().pose();
        lastNanos = System.nanoTime();
    }

    @Override
    public void loop() {
        robot.update();

        if (gamepad1.a && !lastA) {
            robot.follower().setPose(new Pose(0, 0, 0));
            lastPose = robot.follower().pose();
        }
        if (gamepad1.b && !lastB) {
            maxSpeed = 0;
            maxTurnRate = 0;
        }
        lastA = gamepad1.a;
        lastB = gamepad1.b;

        Pose pose = robot.follower().pose();
        long now = System.nanoTime();
        double dt = (now - lastNanos) / 1e9;
        if (dt > 0) {
            speed = Math.hypot(pose.x() - lastPose.x(), pose.y() - lastPose.y()) / dt;
            double dh = Math.atan2(Math.sin(pose.heading() - lastPose.heading()),
                    Math.cos(pose.heading() - lastPose.heading()));
            turnRate = Math.toDegrees(dh) / dt;
            maxSpeed = Math.max(maxSpeed, speed);
            maxTurnRate = Math.max(maxTurnRate, Math.abs(turnRate));
        }
        lastPose = pose;
        lastNanos = now;

        telemetry.addData("x (in)", "%.2f", pose.x());
        telemetry.addData("y (in)", "%.2f", pose.y());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("speed (in/s)", "%.1f", speed);
        telemetry.addData("max speed (in/s)", "%.1f", maxSpeed);
        telemetry.addData("turn rate (deg/s)", "%.1f", turnRate);
        telemetry.addData("max turn rate (deg/s)", "%.1f", maxTurnRate);
        telemetry.addData("stick (fwd, strafe, turn)", "%.2f, %.2f, %.2f",
                -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
