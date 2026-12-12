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
    private final ServoImplEx servo1;
    private final ServoImplEx servo2;
    private double targetAngle = 0;
    private boolean backAim = false;

    public Turret(HardwareMap hardwareMap) {
        servo1 = createServo(hardwareMap,
            TurretConstants.SERVO_1_NAME, TurretConstants.SERVO_1_DIRECTION);
        servo2 = createServo(hardwareMap,
            TurretConstants.SERVO_2_NAME, TurretConstants.SERVO_2_DIRECTION);
    }

    public static ServoImplEx createServo(HardwareMap hardwareMap, String name,
                                          Servo.Direction direction) {
        ServoImplEx servo = hardwareMap.get(ServoImplEx.class, name);

        servo.setPwmRange(new PwmControl.PwmRange(
            TurretConstants.MIN_PULSE_US, TurretConstants.MAX_PULSE_US));
        servo.setDirection(direction);
        return servo;
    }

    public Command turnTo(double degrees) {
        return instant(() -> setAngle(degrees)).requiring(servo1, servo2);
    }

    public Command turnBy(double degrees) {
        return instant(() -> setAngle(targetAngle + degrees)).requiring(servo1, servo2);
    }

    /**
     * Toggles which side the turret aims from (0 or 180 degrees). Does not move the servos
     * itself, so it won't cancel a running aimAt, which applies the new side on its next loop.
     */
    public void flip() {
        backAim = !backAim;
    }

    public boolean isBackAim() {
        return backAim;
    }

    private double aimOffset() {
        return backAim ? 180 : 0;
    }

    public Command aimAt(Supplier<Pose> robotPose, Pose target) {
        return Command.build()
            .setExecute(() -> {
                Pose robot = robotPose.get();
                double fieldAngle = Math.atan2(target.y() - robot.y(), target.x() - robot.x());
                setAngle(Math.toDegrees(fieldAngle - robot.heading()) + aimOffset());
            })
            .setDone(() -> false)
            .requiring(servo1, servo2);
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

        servo1.setPosition(toServoPosition(targetAngle, TurretConstants.SERVO_1_TRIM_DEGREES));
        servo2.setPosition(toServoPosition(targetAngle, TurretConstants.SERVO_2_TRIM_DEGREES));
    }

    public static double toServoDegrees(double turretDegrees) {
        return turretDegrees * TurretConstants.SERVO_DEGREES_PER_TURRET_DEGREE;
    }

    public static double toServoPosition(double turretDegrees, double trimServoDegrees) {
        double offset = (toServoDegrees(turretDegrees) + trimServoDegrees)
            / TurretConstants.SERVO_RANGE_DEGREES;
        return Range.clip(0.5 + offset, 0, 1);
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
