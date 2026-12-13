package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotContainer;

@TeleOp(name = "TeleOp Red")
public class TeleopRed extends Teleop {
    public TeleopRed() {
        super(RobotContainer.Alliance.RED);
    }
}
