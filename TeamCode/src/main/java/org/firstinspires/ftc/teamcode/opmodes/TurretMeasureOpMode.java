package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Constants.TurretConstants;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

// Steps the turret to find its endstop angles. It ignores the endstop limits, so stop before
// the turret reaches a hard stop. Angles shown are commanded; the servos report no feedback.
@TeleOp(name = "Turret Measure")
public class TurretMeasureOpMode extends OpMode {
    private static final double FINE_STEP_DEGREES = 2;
    private static final double COARSE_STEP_DEGREES = 10;

    private ServoImplEx servo1;
    private ServoImplEx servo2;
    private double turretAngle = 0;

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

        // The furthest the servos can travel to either side of center.
        double maxAngle = TurretConstants.SERVO_RANGE_DEGREES / 2
            / TurretConstants.SERVO_DEGREES_PER_TURRET_DEGREE;
        turretAngle = Range.clip(turretAngle, -maxAngle, maxAngle);

        double position = Turret.toServoPosition(turretAngle);
        servo1.setPosition(position);
        servo2.setPosition(position);

        telemetry.addData("Servo angle", "%.1f deg", Turret.toServoDegrees(turretAngle));
        telemetry.addData("Turret angle", "%.1f deg (+ is left)", turretAngle);
        telemetry.addLine("D-pad left/right: 2 deg, up/down: 10 deg (up = left)");
        telemetry.addLine("A: back to 0");
    }
}
