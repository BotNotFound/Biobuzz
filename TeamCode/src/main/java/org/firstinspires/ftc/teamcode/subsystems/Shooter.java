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
    private boolean fullPower = false;
    private double targetRpm = ShooterConstants.TARGET_RPM;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, ShooterConstants.MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
            new PIDFCoefficients(ShooterConstants.P, 0.0,
                ShooterConstants.D, ShooterConstants.F));
    }

    public Command run() {
        return Command.build()
            .setExecute(() -> {
                running = true;
                motor.setVelocity(rpmToTicksPerSecond(targetRpm));
            })
            .setEnd(endCondition -> {
                motor.setVelocity(0);
                running = false;
            })
            .requiring(motor);
    }

    /**
     * Open-loop 100% duty with no velocity control, for measuring the flywheel's real loaded
     * top speed (the value LOADED_MAX_RPM should hold). Restores velocity control when it ends.
     */
    public Command runFullPower() {
        return Command.build()
            .setExecute(() -> {
                running = true;
                fullPower = true;
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setPower(1.0);
            })
            .setEnd(endCondition -> {
                motor.setPower(0);
                motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                running = false;
                fullPower = false;
            })
            .requiring(motor);
    }

    public boolean isFullPower() {
        return fullPower;
    }

    public Command stop() {
        return instant(() -> {
            motor.setVelocity(0);
            running = false;
        }).requiring(motor);
    }

    // Toggle lets a single button edge flip between run()/stop() without the OpMode tracking
    // last-button-state itself, replacing ToggleOpMode's lastA/running fields.
    public Command toggle() {
        return isRunning() ? stop() : run();
    }

    public boolean isRunning() {
        return running;
    }

    /** Sets the wheel RPM target, clamped to what the motor can reach. Takes effect next loop. */
    public void setTargetRpm(double rpm) {
        double max = ShooterConstants.LOADED_MAX_RPM * ShooterConstants.WHEEL_RPM_PER_MOTOR_RPM;
        targetRpm = Math.max(0, Math.min(max, rpm));
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getMotorRpm() {
        return motor.getVelocity() * 60.0 / ShooterConstants.TICKS_PER_REV;
    }

    public double getRpm() {
        return getMotorRpm() * ShooterConstants.WHEEL_RPM_PER_MOTOR_RPM;
    }

    public boolean atSpeed() {
        return isRunning()
            && Math.abs(getRpm() - targetRpm) <= ShooterConstants.RPM_TOLERANCE;
    }

    private static double rpmToTicksPerSecond(double wheelRpm) {
        double motorRpm = wheelRpm / ShooterConstants.WHEEL_RPM_PER_MOTOR_RPM;
        return motorRpm / 60.0 * ShooterConstants.TICKS_PER_REV;
    }
}
