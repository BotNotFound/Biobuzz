package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.util.Alliance;

@TeleOp(name = "TeleOp Red")
public class TeleopRed extends Teleop {
    public TeleopRed() {
        super(Alliance.RED);
    }
}
