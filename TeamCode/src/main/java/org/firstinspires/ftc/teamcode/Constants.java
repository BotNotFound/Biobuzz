package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

public class Constants {

    public static class IntakeConstants {
        public static final String MOTOR_NAME = "intake";
        public static final DcMotorSimple.Direction DIRECTION = DcMotorSimple.Direction.REVERSE;
        // 10% below full power.
        public static final double RUN_POWER = 0.9;
        // While shooting with the gate open: 25% below full power.
        public static final double SHOOT_POWER = 0.75;
        public static final double REVERSE_POWER = -0.5;
        // TeleOp, while just driving (no intake/outtake/shoot button held).
        public static final double IDLE_POWER = 0.25;
    }

    public static class ShooterConstants {
        public static final String MOTOR_NAME = "shooter";
        public static final double RUN_POWER = 1.0;

        public static final double TICKS_PER_REV = 28;
        public static final double MAX_RPM = 6000;
        public static final double MOTOR_PULLEY_TEETH = 48;
        public static final double WHEEL_PULLEY_TEETH = 72;
        public static final double WHEEL_RPM_PER_MOTOR_RPM = MOTOR_PULLEY_TEETH / WHEEL_PULLEY_TEETH;
        // TODO: tune the target wheel RPM on the robot.
        public static final double TARGET_RPM = 3300;
        public static final double RPM_TOLERANCE = 75;
        // TeleOp, when RT is not held: the flywheel idles at this fraction of the target RPM.
        public static final double IDLE_FRACTION = 0.7;
        // While idling, if the wheel ends up this far above the idle speed (the target dropped as
        // the robot moved closer), it coasts back down instead of braking.
        public static final double IDLE_COAST_MARGIN_RPM = 150;

        // The speed the motor actually reaches under flywheel load, NOT its no-load free speed.
        // F is a feedforward -- it converts the target into the duty needed to hold it -- so it
        // has to be calibrated against the loaded speed. Using MAX_RPM (6000) here was the bug
        // that stopped the gate ever opening: F * target commanded only ~0.675 duty where the
        // loaded flywheel needs ~0.72, and with I = 0 the shortfall left atSpeed() permanently
        // false, 102 wheel rpm short of a 75 rpm tolerance.
        // MEASURE THIS ON THE ROBOT: run the shooter at full power and read the steady motor rpm.
        public static final double LOADED_MAX_RPM = 5190; // measured 3460 wheel rpm * 1.5

        // Velocity control needs the feedforward: holding a steady speed needs steady duty, and
        // P alone can only produce duty proportional to error, so it would have to run a large
        // error (or an absurd gain) to hold speed. F does the work and P trims what is left.
        // Measured in FTCSim 2026-12-06 (plateau against the 2700 target, 75 rpm tolerance):
        //   F=11.70 (no-load), P=10   -> 2598, 102 short, atSpeed NEVER, gate NEVER opened
        //   F=0,              P=1200  -> 2672,  28 short, atSpeed 1.83 s   (works, silly gains)
        //   F=12.54,          P=10    -> 2696,   4 short, atSpeed 2.67 s
        //   F=12.54,          P=50    -> 2701,  -1 short, atSpeed 1.92 s   <- this one
        public static final double P = 50.0;
        // D is 0: the sim measured it inert (0 and 20 identical -- nothing to damp, and the
        // simulated velocity is noiseless). Raise it only if the real flywheel rings, and watch
        // for encoder-noise amplification.
        public static final double D = 0.0;
        public static final double F = 32767.0 / (LOADED_MAX_RPM / 60.0 * TICKS_PER_REV);
    }

    public static class TransferConstants {
        public static final String MOTOR_NAME = "transfer";
        // 10% below full power.
        public static final double RUN_POWER = 0.9;
        // While shooting with the gate open: 25% below full power.
        public static final double SHOOT_POWER = 0.75;
        public static final double REVERSE_POWER = -0.5;

        public static final String GATE_SERVO_NAME = "gate";
        // Enabled = blocking shots, disabled = open.
        public static final double GATE_ENABLED_POSITION = 0.0;
        public static final double GATE_DISABLED_POSITION = 0.5;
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
        // Total turret travel of 360 degrees, centered on forward.
        public static final double LEFT_ENDSTOP_DEGREES = 180;
        public static final double RIGHT_ENDSTOP_DEGREES = 180;
        // Per-servo correction in servo degrees, so the two servos agree on where the turret
        // is. Find these with TurretMeasureOpMode.
        public static final double SERVO_1_TRIM_DEGREES = 0;
        public static final double SERVO_2_TRIM_DEGREES = 0;
        public static final double ENDSTOP_SWITCH_DEGREES = 10;
    }

    public static class AutoConstants {
        // Intake/transfer power used to hold balls while the gate is closed.
        public static final double HOLD_POWER = 0.1;
        public static final double SHOT_MS = 2000;
        // Time spent driving with the shooter spinning up before the first shot (pass as shootCycle's minDriveMs). Unused since the shoot autos were removed.
        public static final double SPIN_UP_MS = 2000;
        public static final double BALL_WAIT_MS = 1000;
        // If the shooter is not at speed this long into a shot window, open the gate anyway.
        public static final double GATE_TIMEOUT_MS = 1000;
        public static final double TURRET_FORWARD_DEGREES = 0;
        public static final double TURRET_BACK_DEGREES = 180;
    }

    public static class ControlConstants {
        public static final double TRIGGER_THRESHOLD = 0.5;
        // TeleOp drivetrain speed as a fraction of full speed (driving and turning).
        public static final double DRIVE_SPEED = 0.8;
    }

    public static class FieldConstants {
        // Pedro coordinates (inches): (0,0) is the bottom left of the field, (142,142) the top
        // right. The robot always uses Red-alliance coordinates, whichever alliance it is on.

        // Hive cells the turret aims at; gamepad 2 Y switches between them. The lower cell is
        // measured on the field.
        public static final Pose HIVE_LOWER = new Pose(57.55, 50, 0);
        public static final Pose HIVE_UPPER = new Pose(57.55, 92, 0);

        // Pose the robot is reset to when both drivers press D-pad up: bottom left corner,
        // facing straight up the field.
        public static final Pose RESET_POSE = new Pose(2, 2, Math.toRadians(90));

        // TeleOp start pose when no autonomous has run.
        public static final Pose DEFAULT_START = new Pose(0, 0, 0);
    }

    // TODO: DriveConstants
}
