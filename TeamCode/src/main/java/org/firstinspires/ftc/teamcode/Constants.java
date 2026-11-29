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
        public static final String SERVO_1_NAME = "servo1";
        public static final String SERVO_2_NAME = "servo2";
        public static final double MIN_PULSE_US = 500;
        public static final double MAX_PULSE_US = 2500;
        public static final double SERVO_RANGE_DEGREES = 1800;
        // The servos turn 2.75 degrees for every 1 degree of turret rotation.
        public static final double SERVO_DEGREES_PER_TURRET_DEGREE = 2.75;
        public static final Servo.Direction SERVO_1_DIRECTION = Servo.Direction.FORWARD;
        public static final Servo.Direction SERVO_2_DIRECTION = Servo.Direction.FORWARD;
        public static final double LEFT_ENDSTOP_DEGREES = Double.NaN;
        public static final double RIGHT_ENDSTOP_DEGREES = Double.NaN;
        public static final double ENDSTOP_SWITCH_DEGREES = 10;
    }

    // TODO: DriveConstants, FieldConstants
}
