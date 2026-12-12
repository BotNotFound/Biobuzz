package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Constants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

// Lines up the two turret servos and checks the endstops. It ignores the endstop limits, so stop
// before the turret reaches a hard stop. Angles shown are commanded; the servos report no feedback.
@TeleOp(name = "Turret Measure", group = "util")
public class TurretMeasureOpMode extends OpMode {
    private static final double FINE_STEP_DEGREES = 2;
    private static final double COARSE_STEP_DEGREES = 10;
    private static final double TRIM_STEP_SERVO_DEGREES = 1.8; // half the servo's 4 us deadband

    private ServoImplEx servo1;
    private ServoImplEx servo2;
    private double turretAngle = 0;
    private double servo1Trim = TurretConstants.SERVO_1_TRIM_DEGREES;
    private double servo2Trim = TurretConstants.SERVO_2_TRIM_DEGREES;
    private boolean servo1Limp = false;
    private boolean servo2Limp = false;

    @Override
    public void init() {
        servo1 = Turret.createServo(hardwareMap,
            TurretConstants.SERVO_1_NAME, TurretConstants.SERVO_1_DIRECTION);
        servo2 = Turret.createServo(hardwareMap,
            TurretConstants.SERVO_2_NAME, TurretConstants.SERVO_2_DIRECTION);
        telemetry.addLine("Pressing start moves the servos to 0.");
    }

    @Override
    public void loop() {
        if (gamepad1.dpadLeftWasPressed()) turretAngle += FINE_STEP_DEGREES;
        if (gamepad1.dpadRightWasPressed()) turretAngle -= FINE_STEP_DEGREES;
        if (gamepad1.dpadUpWasPressed()) turretAngle += COARSE_STEP_DEGREES;
        if (gamepad1.dpadDownWasPressed()) turretAngle -= COARSE_STEP_DEGREES;
        if (gamepad1.aWasPressed()) turretAngle = 0;

        if (gamepad1.xWasPressed()) servo1Limp = !servo1Limp;
        if (gamepad1.yWasPressed()) servo2Limp = !servo2Limp;
        if (gamepad1.leftBumperWasPressed()) servo2Trim -= TRIM_STEP_SERVO_DEGREES;
        if (gamepad1.rightBumperWasPressed()) servo2Trim += TRIM_STEP_SERVO_DEGREES;

        // The furthest the servos can travel to either side of center.
        double maxAngle = TurretConstants.SERVO_RANGE_DEGREES / 2
            / TurretConstants.SERVO_DEGREES_PER_TURRET_DEGREE;
        turretAngle = Range.clip(turretAngle, -maxAngle, maxAngle);

        drive(servo1, servo1Limp, servo1Trim);
        drive(servo2, servo2Limp, servo2Trim);

        telemetry.addData("Turret angle", "%.1f deg (+ is left)", turretAngle);
        telemetry.addData("Motor angle", "%.1f deg", Turret.toServoDegrees(turretAngle));
        telemetry.addData("Servo 1", servo1Limp ? "LIMP" : "holding");
        telemetry.addData("Servo 2", servo2Limp ? "LIMP" : "holding");
        telemetry.addData("Servo 1 trim", "%.1f servo deg", servo1Trim);
        telemetry.addData("Servo 2 trim", "%.1f servo deg  <- copy into Constants", servo2Trim);
        telemetry.addLine("D-pad left/right: small step, up/down: big step (up = left)");
        telemetry.addLine("A: back to 0   X/Y: servo 1/2 limp   LB/RB: servo 2 trim");
    }

    private void drive(ServoImplEx servo, boolean limp, double trim) {
        if (limp) {
            servo.setPwmDisable();
        } else {
            servo.setPwmEnable();
            servo.setPosition(Turret.toServoPosition(turretAngle, trim));
        }
    }
}
