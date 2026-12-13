package org.firstinspires.ftc.teamcode.opmodes;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

// B: toggle shooter on/off.
// DPAD UP/DOWN: target RPM +/- 100.   DPAD RIGHT/LEFT: target RPM +/- 25.
@TeleOp(name = "ShooterToggle", group = "util")
public class ShooterToggleOpMode extends OpMode {
    private static final double COARSE_STEP_RPM = 100;
    private static final double FINE_STEP_RPM = 25;

    private Shooter shooter;
    private boolean lastB = false;
    private boolean lastUp = false;
    private boolean lastDown = false;
    private boolean lastRight = false;
    private boolean lastLeft = false;

    @Override
    public void init() {
        Scheduler.reset();
        shooter = new Shooter(hardwareMap);
    }

    @Override
    public void loop() {
        boolean b = gamepad1.b;
        if (b && !lastB) {
            shooter.toggle().schedule();
        }
        lastB = b;

        if (gamepad1.dpad_up && !lastUp) shooter.setTargetRpm(shooter.getTargetRpm() + COARSE_STEP_RPM);
        if (gamepad1.dpad_down && !lastDown) shooter.setTargetRpm(shooter.getTargetRpm() - COARSE_STEP_RPM);
        if (gamepad1.dpad_right && !lastRight) shooter.setTargetRpm(shooter.getTargetRpm() + FINE_STEP_RPM);
        if (gamepad1.dpad_left && !lastLeft) shooter.setTargetRpm(shooter.getTargetRpm() - FINE_STEP_RPM);
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;

        Scheduler.execute();

        telemetry.addData("Running", shooter.isRunning());
        telemetry.addData("Target RPM", shooter.getTargetRpm());
        telemetry.addData("Actual RPM", shooter.getRpm());
        telemetry.addData("At speed", shooter.atSpeed());
        telemetry.update();
    }

    @Override
    public void stop() {
        shooter.stop().schedule();
        Scheduler.execute();
    }
}
