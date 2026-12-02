package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotContainer;

@TeleOp(name = "Drivetrain TeleOp")
public class DrivetrainTeleop extends OpMode {

    private RobotContainer robot;

    @Override
    public void init() {
        robot = new RobotContainer(hardwareMap, gamepad1, gamepad2);
    }

    @Override
    public void loop() {
        robot.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
