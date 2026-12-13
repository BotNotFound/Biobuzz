package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

// B: toggle shooter on/off (velocity control).
// X: toggle open-loop full power (read Actual RPM x1.5 = motor rpm -> LOADED_MAX_RPM).
// DPAD UP/DOWN: target RPM +/- 100.   DPAD RIGHT/LEFT: target RPM +/- 25.
@TeleOp(name = "ShooterToggle", group = "util")
public class ShooterToggleOpMode extends OpMode {
    private static final double COARSE_STEP_RPM = 100;
    private static final double FINE_STEP_RPM = 25;

    private Shooter shooter;
    private boolean lastB = false;
    private boolean lastX = false;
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

        // X: toggle open-loop full power, to read the flywheel's real top speed.
        boolean x = gamepad1.x;
        if (x && !lastX) {
            (shooter.isFullPower() ? shooter.stop() : shooter.runFullPower()).schedule();
        }
        lastX = x;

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
        telemetry.addData("Full power", shooter.isFullPower());
        // Keep Target and Actual as plain numbers so Dashboard can graph them together.
        telemetry.addData("Target RPM", shooter.getTargetRpm());
        telemetry.addData("Actual RPM", shooter.getRpm());
        telemetry.addData("Error RPM", shooter.getTargetRpm() - shooter.getRpm());
        telemetry.addData("At speed", shooter.atSpeed());
        telemetry.update();

        // Numeric values sent as a packet so Dashboard can graph them.
        TelemetryPacket packet = new TelemetryPacket();
        packet.put("Target RPM", shooter.getTargetRpm());
        packet.put("Actual RPM", shooter.getRpm());
        packet.put("Error RPM", shooter.getTargetRpm() - shooter.getRpm());
        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    @Override
    public void stop() {
        shooter.stop().schedule();
        Scheduler.execute();
    }
}
