package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.Constants.TurretConstants;

import java.util.function.Supplier;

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

    public Command aimAt(Supplier<Pose> robotPose, Pose target) {
        return Command.build()
            .setExecute(() -> {
                Pose robot = robotPose.get();
                double fieldAngle = Math.atan2(target.y() - robot.y(), target.x() - robot.x());
                setAngle(Math.toDegrees(fieldAngle - robot.heading()));
            })
            .setDone(() -> false)
            .requiring(leftServo, rightServo);
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    private void setAngle(double degrees) {
        // A bad pose reading must not reach the servos.
        if (Double.isNaN(degrees) || Double.isInfinite(degrees)) return;

        targetAngle = wrapAngle(degrees, targetAngle,
            -travelTo(TurretConstants.RIGHT_ENDSTOP_DEGREES),
            travelTo(TurretConstants.LEFT_ENDSTOP_DEGREES));

        double servoDegrees = targetAngle / TurretConstants.TURRET_DEGREES_PER_SERVO_DEGREE;
        double offset = servoDegrees / TurretConstants.SERVO_RANGE_DEGREES;
        double position = Range.clip(0.5 + offset, 0, 1);
        leftServo.setPosition(position);
        rightServo.setPosition(position);
    }

    private static double wrapAngle(double degrees, double current, double min, double max) {
        double wrapped = Math.IEEEremainder(degrees, 360);
        double best = Double.NaN;
        for (int turns = -2; turns <= 2; turns++) {
            double candidate = wrapped + 360 * turns;
            if (candidate >= min && candidate <= max
                    && (Double.isNaN(best)
                        || Math.abs(candidate - current) < Math.abs(best - current))) {
                best = candidate;
            }
        }
        if (!Double.isNaN(best)) return best;

        double toMax = Math.abs(Math.IEEEremainder(degrees - max, 360));
        double toMin = Math.abs(Math.IEEEremainder(degrees - min, 360));
        double bias = current > (min + max) / 2
            ? TurretConstants.ENDSTOP_SWITCH_DEGREES
            : -TurretConstants.ENDSTOP_SWITCH_DEGREES;
        return toMax - bias < toMin ? max : min;
    }

    private static double travelTo(double endstopDegrees) {
        return Double.isNaN(endstopDegrees) ? 0 : endstopDegrees;
    }
}
