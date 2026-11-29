package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

@TeleOp(name = "Shooter Toggle")
public class ShooterToggleOpMode extends OpMode {
    private DcMotor shooter;
    private DcMotor transfer;
    private boolean running = false;
    private boolean transferRunning = false;
    private boolean lastA = false;
    private boolean lastB = false;

    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotor.class, "shooter");
        transfer = hardwareMap.get(DcMotor.class, "transfer");
    }

    @Override
    public void loop() {
        boolean a = gamepad1.a;
        if (a && !lastA) {
            running = !running;
            shooter.setPower(running ? 1.0 : 0.0);
        }
        lastA = a;

        boolean b = gamepad1.b;
        if (b && !lastB) {
            transferRunning = !transferRunning;
            transfer.setPower(transferRunning ? 1.0 : 0.0);
        }
        lastB = b;
    }
}
