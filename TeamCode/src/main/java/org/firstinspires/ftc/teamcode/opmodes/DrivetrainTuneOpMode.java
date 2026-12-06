package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

// Drivetrain-only tuning. Only the drivetrain and Pinpoint are touched, so it runs without the
// other mechanisms plugged in. Gamepad 1 only.
//
// Switch modes with LEFT BUMPER.
//
// WHEEL TEST mode (put the robot on blocks): hold a button to spin one wheel at the test power.
//   X = FL    Y = FR    A = BL    B = BR
//   A wheel that spins backward needs its direction flipped in pedro/Constants.java.
//   Dpad up/down changes the test power.
//
// DRIVE mode: field-centric driving, left stick = motion, right stick = rotation.
//   A = reset pose to (0, 0, 0)    B = reset max readouts
//   Dpad up/down = drive power scale (limits the stick input)
//   Telemetry shows pose and speed, for checking Pinpoint directions, offsets and drift.
@TeleOp(name = "Drivetrain Tune", group = "Test")
public class DrivetrainTuneOpMode extends OpMode {

    private Follower follower;
    private DcMotor fl, fr, bl, br;

    private boolean wheelTest = true;
    private double testPower = 0.3;
    private double driveScale = 1.0;

    private Pose lastPose;
    private long lastNanos;
    private double speed, turnRate, maxSpeed, maxTurnRate;
    private boolean lastBumper, lastA, lastB, lastUp, lastDown;

    @Override
    public void init() {
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        // These are the same motor objects the follower uses, so the directions set from the
        // config already apply when they are driven directly in wheel test mode.
        fl = hardwareMap.get(DcMotor.class, "FL");
        fr = hardwareMap.get(DcMotor.class, "FR");
        bl = hardwareMap.get(DcMotor.class, "BL");
        br = hardwareMap.get(DcMotor.class, "BR");
        telemetry.addLine("Drivetrain Tune. Left bumper switches wheel test / drive mode.");
    }

    @Override
    public void start() {
        follower.setPose(new Pose(0, 0, 0));
        lastPose = follower.pose();
        lastNanos = System.nanoTime();
    }

    @Override
    public void loop() {
        boolean up = gamepad1.dpad_up && !lastUp;
        boolean down = gamepad1.dpad_down && !lastDown;
        boolean pressA = gamepad1.a && !lastA;
        boolean pressB = gamepad1.b && !lastB;

        if (gamepad1.left_bumper && !lastBumper) {
            wheelTest = !wheelTest;
            setWheels(0, 0, 0, 0);
            if (!wheelTest) {
                follower.setPose(new Pose(0, 0, 0));
                lastPose = follower.pose();
            }
        }

        if (wheelTest) {
            if (up) testPower = Math.min(1.0, testPower + 0.05);
            if (down) testPower = Math.max(0.05, testPower - 0.05);
            setWheels(
                    gamepad1.x ? testPower : 0,
                    gamepad1.y ? testPower : 0,
                    gamepad1.a ? testPower : 0,
                    gamepad1.b ? testPower : 0);

            telemetry.addLine("MODE: WHEEL TEST (robot on blocks)");
            telemetry.addData("test power", "%.2f  (dpad up/down)", testPower);
            telemetry.addLine("X = FL   Y = FR   A = BL   B = BR");
            telemetry.addData("FL", "%s", gamepad1.x ? "spinning" : "-");
            telemetry.addData("FR", "%s", gamepad1.y ? "spinning" : "-");
            telemetry.addData("BL", "%s", gamepad1.a ? "spinning" : "-");
            telemetry.addData("BR", "%s", gamepad1.b ? "spinning" : "-");
        } else {
            if (up) driveScale = Math.min(1.0, driveScale + 0.1);
            if (down) driveScale = Math.max(0.1, driveScale - 0.1);
            if (pressA) {
                follower.setPose(new Pose(0, 0, 0));
                lastPose = follower.pose();
            }
            if (pressB) {
                maxSpeed = 0;
                maxTurnRate = 0;
            }

            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y * driveScale,
                    gamepad1.left_stick_x * driveScale,
                    gamepad1.right_stick_x * driveScale,
                    follower.pose().heading());
            follower.manual(powers);
            follower.update();

            Pose pose = follower.pose();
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

            telemetry.addLine("MODE: DRIVE (A = reset pose, B = reset max)");
            telemetry.addData("drive scale", "%.1f  (dpad up/down)", driveScale);
            telemetry.addData("x (in)", "%.2f", pose.x());
            telemetry.addData("y (in)", "%.2f", pose.y());
            telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
            telemetry.addData("speed (in/s)", "%.1f", speed);
            telemetry.addData("max speed (in/s)", "%.1f", maxSpeed);
            telemetry.addData("turn rate (deg/s)", "%.1f", turnRate);
            telemetry.addData("max turn rate (deg/s)", "%.1f", maxTurnRate);
        }
        telemetry.update();

        lastBumper = gamepad1.left_bumper;
        lastA = gamepad1.a;
        lastB = gamepad1.b;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
    }

    @Override
    public void stop() {
        setWheels(0, 0, 0, 0);
    }

    private void setWheels(double flPower, double frPower, double blPower, double brPower) {
        fl.setPower(flPower);
        fr.setPower(frPower);
        bl.setPower(blPower);
        br.setPower(brPower);
    }
}
