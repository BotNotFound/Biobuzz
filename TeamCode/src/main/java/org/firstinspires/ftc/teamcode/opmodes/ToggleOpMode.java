package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Toggle", group = "util")
public class ToggleOpMode extends OpMode {
    private DcMotor intake;
    private DcMotor transfer;
    private DcMotor shooter;
    private boolean intakeRunning = false;
    private boolean transferRunning = false;
    private boolean shooterRunning = false;
    private boolean lastX = false;
    private boolean lastA = false;
    private boolean lastB = false;

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        shooter = hardwareMap.get(DcMotor.class, "shooter");
    }

    @Override
    public void loop() {
        boolean x = gamepad1.x;
        if (x && !lastX) {
            intakeRunning = !intakeRunning;
            intake.setPower(intakeRunning ? 1.0 : 0.0);
        }
        lastX = x;

        boolean a = gamepad1.a;
        if (a && !lastA) {
            transferRunning = !transferRunning;
            transfer.setPower(transferRunning ? 1.0 : 0.0);
        }
        lastA = a;

        boolean b = gamepad1.b;
        if (b && !lastB) {
            shooterRunning = !shooterRunning;
            shooter.setPower(shooterRunning ? 1.0 : 0.0);
        }
        lastB = b;
    }
}
