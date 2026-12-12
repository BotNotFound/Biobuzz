package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotContainer;

@TeleOp(name = "TeleOp")
public class Teleop extends OpMode {

    private RobotContainer robot;

    @Override
    public void init() {
        robot = new RobotContainer(hardwareMap, gamepad1, gamepad2);
    }

    @Override
    public void start() {
        robot.getAutoPose();
    }
    @Override
    public void loop() {
        robot.update();

        Pose pose = robot.follower().pose();
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("x / y (in)", "%.1f / %.1f", pose.x(), pose.y());
        telemetry.addData("heading resets (START)", robot.headingResets());
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
