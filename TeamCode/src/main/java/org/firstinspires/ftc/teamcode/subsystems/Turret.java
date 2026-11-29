package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Constants.TurretConstants;

import static com.pedropathing.ivy.commands.Commands.instant;

public class Turret {
    private final ServoImplEx leftServo;
    private final ServoImplEx rightServo;
    private double targetAngle = 0;

    public Turret(HardwareMap hardwareMap) {
        leftServo = createServo(hardwareMap,
            TurretConstants.LEFT_SERVO_NAME, TurretConstants.LEFT_DIRECTION);
        rightServo = createServo(hardwareMap,
            TurretConstants.RIGHT_SERVO_NAME, TurretConstants.RIGHT_DIRECTION);
    }

    private static ServoImplEx createServo(HardwareMap hardwareMap, String name,
                                           Servo.Direction direction) {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, name);

        servo.setPwmRange(new PwmControl.PwmRange(
            TurretConstants.MIN_PULSE_US, TurretConstants.MAX_PULSE_US));
        servo.setDirection(direction);
        return servo;
    }

    public Command turnTo(double degrees) {
        return instant(() -> setAngle(degrees)).requiring(leftServo, rightServo);
    }

    public Command turnBy(double degrees) {
        return instant(() -> setAngle(targetAngle + degrees)).requiring(leftServo, rightServo);
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    private void setAngle(double degrees) {
        targetAngle = Range.clip(Math.IEEEremainder(degrees, 360),
            -travelTo(TurretConstants.RIGHT_ENDSTOP_DEGREES),
            travelTo(TurretConstants.LEFT_ENDSTOP_DEGREES));

        double servoDegrees = targetAngle / TurretConstants.TURRET_DEGREES_PER_SERVO_DEGREE;
        double offset = servoDegrees / TurretConstants.SERVO_RANGE_DEGREES;
        double position = Range.clip(0.5 + offset, 0, 1);
        leftServo.setPosition(position);
        rightServo.setPosition(position);
    }

    // An unset (NaN) endstop allows no travel. Clipping against NaN would not limit at all.
    private static double travelTo(double endstopDegrees) {
        return Double.isNaN(endstopDegrees) ? 0 : endstopDegrees;
    }
}
