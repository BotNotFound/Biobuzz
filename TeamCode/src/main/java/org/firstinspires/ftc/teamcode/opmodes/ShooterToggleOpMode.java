package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Toggle", group = "util")
public class ShooterToggleOpMode extends OpMode {
    private DcMotor shooter;
    private boolean shooterRunning = false;
    private boolean lastB = false;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotor.class, "shooter");
    }

    @Override
    public void loop() {

        boolean b = gamepad1.b;
        if (b && !lastB) {
            shooterRunning = !shooterRunning;
            shooter.setPower(shooterRunning ? 1.0 : 0.0);
        }
        lastB = b;
    }
}
