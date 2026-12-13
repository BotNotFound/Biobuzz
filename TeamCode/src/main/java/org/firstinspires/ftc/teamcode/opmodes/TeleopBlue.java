package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.RobotContainer;

@TeleOp(name = "TeleOp Blue")
public class TeleopBlue extends Teleop {
    public TeleopBlue() {
        super(RobotContainer.Alliance.BLUE);
    }
}
