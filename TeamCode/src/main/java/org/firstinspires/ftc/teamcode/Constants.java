package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Servo;

public class Constants {

    public static class IntakeConstants {
        public static final String MOTOR_NAME = "intake";
        public static final double RUN_POWER = 1.0;
        public static final double REVERSE_POWER = -0.5;
    }

    public static class ShooterConstants {
        public static final String MOTOR_NAME = "shooter";
        public static final double RUN_POWER = 1.0;
    }

    public static class TransferConstants {
        public static final String MOTOR_NAME = "transfer";
        public static final double RUN_POWER = 1.0;
        public static final double REVERSE_POWER = -0.5;
    }

    public static class TurretConstants {
        public static final String LEFT_SERVO_NAME = "turretLeft";
        public static final String RIGHT_SERVO_NAME = "turretRight";
        public static final double MIN_PULSE_US = 500;
        public static final double MAX_PULSE_US = 2500;
        public static final double SERVO_RANGE_DEGREES = 300;
        // Gearing: the turret turns 2.75 degrees for every 1 degree of servo rotation.
        public static final double TURRET_DEGREES_PER_SERVO_DEGREE = 2.75;
        // Flip both if positive angles turn the turret clockwise. Flip only one if the
        // servos are mounted so that they push against each other.
        public static final Servo.Direction LEFT_DIRECTION = Servo.Direction.FORWARD;
        public static final Servo.Direction RIGHT_DIRECTION = Servo.Direction.FORWARD;
        // Narrow these if wires or the frame limit travel.
        public static final double MIN_ANGLE = -150;
        public static final double MAX_ANGLE = 150;
    }

    // TODO: DriveConstants, FieldConstants
}
