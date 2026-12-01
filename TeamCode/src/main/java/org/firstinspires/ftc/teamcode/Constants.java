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

        // goBILDA Yellow Jacket encoder resolution at the output shaft. ASSUMPTION: 1:1 (6000 RPM)
        // motor = 28 ticks/rev. Change for other ratios (e.g. 3.7:1 = 103.8, 5.2:1 = 145.1).
        // 6000 RPM Yellow Jacket (1:1) = 28 ticks/rev at the motor shaft.
        public static final double TICKS_PER_REV = 28;
        public static final double MAX_RPM = 6000;
        // 48-tooth motor pulley driving a 72-tooth shooter pulley: the wheel turns slower.
        public static final double MOTOR_PULLEY_TEETH = 48;
        public static final double WHEEL_PULLEY_TEETH = 72;
        // Wheel RPM = motor RPM * MOTOR_PULLEY_TEETH / WHEEL_PULLEY_TEETH (max wheel RPM = 4000).
        public static final double WHEEL_RPM_PER_MOTOR_RPM = MOTOR_PULLEY_TEETH / WHEEL_PULLEY_TEETH;
        // Target and tolerance are in SHOOTER WHEEL RPM.
        // TODO: tune the target wheel RPM on the robot.
        public static final double TARGET_RPM = 2700;
        public static final double RPM_TOLERANCE = 75;

        // Built-in velocity PIDF. Tune F first (~32767 / max ticks/sec), then add a little P.
        public static final double P = 10.0;
        public static final double I = 0.0;
        public static final double D = 0.0;
        public static final double F = 32767.0 / (MAX_RPM / 60.0 * TICKS_PER_REV);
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
