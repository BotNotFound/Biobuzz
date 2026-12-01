package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Constants.ShooterConstants;

import static com.pedropathing.ivy.commands.Commands.instant;

public class Shooter {
    private final DcMotorEx motor;
    private boolean running = false;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, ShooterConstants.MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
            new PIDFCoefficients(ShooterConstants.P, ShooterConstants.I,
                ShooterConstants.D, ShooterConstants.F));
    }

    // Closed-loop flywheel velocity using the SDK's built-in velocity PIDF.
    public Command run() {
        return Command.build()
            .setExecute(() -> {
                running = true;
                motor.setVelocity(rpmToTicksPerSecond(ShooterConstants.TARGET_RPM));
            })
            .setEnd(endCondition -> {
                motor.setVelocity(0);
                running = false;
            })
            .requiring(motor);
    }

    public Command stop() {
        return instant(() -> {
            motor.setVelocity(0);
            running = false;
        }).requiring(motor);
    }

    // Toggle lets a single button edge flip between run()/stop() without the OpMode tracking
    // last-button-state itself, replacing ShooterToggleOpMode's lastA/running fields.
    public Command toggle() {
        return isRunning() ? stop() : run();
    }

    public boolean isRunning() {
        return running;
    }

    // Shooter wheel RPM (after the pulley reduction).
    public double getRpm() {
        double motorRpm = motor.getVelocity() * 60.0 / ShooterConstants.TICKS_PER_REV;
        return motorRpm * ShooterConstants.WHEEL_RPM_PER_MOTOR_RPM;
    }

    public boolean atSpeed() {
        return isRunning()
            && Math.abs(getRpm() - ShooterConstants.TARGET_RPM) <= ShooterConstants.RPM_TOLERANCE;
    }

    // Converts a wheel RPM to motor encoder ticks/sec.
    private static double rpmToTicksPerSecond(double wheelRpm) {
        double motorRpm = wheelRpm / ShooterConstants.WHEEL_RPM_PER_MOTOR_RPM;
        return motorRpm / 60.0 * ShooterConstants.TICKS_PER_REV;
    }
}
