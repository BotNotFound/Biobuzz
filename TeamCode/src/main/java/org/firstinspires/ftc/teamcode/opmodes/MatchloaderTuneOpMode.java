package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Constants.IntakeConstants;

import java.util.Locale;

// Tunes the matchloader servo positions so the UP and DOWN positions can be copied into Constants.
// Starts at 0.5 when PLAY is pressed; step carefully with the D-pad to avoid stalling into a hard stop.
@TeleOp(name = "Matchloader Tune", group = "util")
public class MatchloaderTuneOpMode extends OpMode {
    private static final String SERVO_NAME = IntakeConstants.MATCHLOADER_SERVO_NAME;
    private static final double MIN_PULSE_US = IntakeConstants.MATCHLOADER_MIN_PULSE_US;
    private static final double MAX_PULSE_US = IntakeConstants.MATCHLOADER_MAX_PULSE_US;
    private static final double COARSE_STEP = 0.05;
    private static final double FINE_STEP = 0.01;
    private static final double START_POSITION = 0.5;

    private Servo servo;
    private double position = START_POSITION;
    private Double savedUp = null;
    private Double savedDown = null;
    private boolean limp = false;

    @Override
    public void init() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) {
            telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        }

        servo = hardwareMap.get(Servo.class, SERVO_NAME);
        if (servo instanceof PwmControl) {
            // Match the 500-2500 us range used on goBILDA Dual Mode Servos for full 300-deg travel.
            ((PwmControl) servo).setPwmRange(new PwmControl.PwmRange(MIN_PULSE_US, MAX_PULSE_US));
        }
        telemetry.addLine("Ready. Pressing start moves '" + SERVO_NAME + "' to " + START_POSITION + ".");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.dpadUpWasPressed()) position += COARSE_STEP;
        if (gamepad1.dpadDownWasPressed()) position -= COARSE_STEP;
        if (gamepad1.dpadRightWasPressed()) position += FINE_STEP;
        if (gamepad1.dpadLeftWasPressed()) position -= FINE_STEP;

        if (gamepad1.bWasPressed()) position = START_POSITION;
        if (gamepad1.xWasPressed()) limp = !limp;

        if (gamepad1.yWasPressed()) savedUp = position;
        if (gamepad1.aWasPressed()) savedDown = position;
        if (gamepad1.leftBumperWasPressed() && savedUp != null) position = savedUp;
        if (gamepad1.rightBumperWasPressed() && savedDown != null) position = savedDown;

        position = Range.clip(position, 0.0, 1.0);

        driveServo();

        telemetry.addData("Servo", limp ? "LIMP (X to enable)" : "HOLDING");
        telemetry.addData("Position (0-1)", "%.3f", position);
        if (servo instanceof PwmControl) {
            PwmControl.PwmRange range = ((PwmControl) servo).getPwmRange();
            double pulseUs = range.usPulseLower + position * (range.usPulseUpper - range.usPulseLower);
            telemetry.addData("Pulse (us)", "%.0f (range %.0f-%.0f)",
                    pulseUs, range.usPulseLower, range.usPulseUpper);
        }
        telemetry.addData("Saved UP (Y/LB)", savedUp == null ? "not set" : String.format(Locale.US, "%.3f", savedUp));
        telemetry.addData("Saved DOWN (A/RB)", savedDown == null ? "not set" : String.format(Locale.US, "%.3f", savedDown));
        telemetry.addLine("D-pad Up/Down: +/- 0.05   Right/Left: +/- 0.01");
        telemetry.addLine("Y/A: save UP/DOWN   LB/RB: go to UP/DOWN");
        telemetry.addLine("B: center (0.5)   X: toggle limp");
        telemetry.update();
    }

    private void driveServo() {
        if (servo instanceof PwmControl) {
            PwmControl pwm = (PwmControl) servo;
            if (limp) {
                if (pwm.isPwmEnabled()) {
                    pwm.setPwmDisable();
                }
                return;
            }
            if (!pwm.isPwmEnabled()) {
                pwm.setPwmEnable();
            }
        }
        if (!limp) {
            servo.setPosition(position);
        }
    }
}
