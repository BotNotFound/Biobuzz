package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.Constants.ShooterConstants;

import static com.pedropathing.ivy.commands.Commands.instant;

/**
 * The flywheel never brakes. Under velocity control a lower target makes the hub drive the motor
 * in reverse to slow it -- with P = 50 that is about full reverse power, a current spike above
 * stall. So whenever the wheel has to slow down it coasts with the motor off instead
 * (RUN_WITHOUT_ENCODER, power 0: in RUN_USING_ENCODER even setPower(0) is a velocity target of 0
 * and brakes).
 */
public class Shooter {
    private final DcMotorEx motor;
    private DcMotor.RunMode mode;
    private boolean running = false;
    private boolean fullPower = false;
    // Idle: true once the coasting wheel has slowed to the idle speed and velocity control holds it.
    private boolean holdingIdle = false;
    private double targetRpm = ShooterConstants.TARGET_RPM;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, ShooterConstants.MOTOR_NAME);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
            new PIDFCoefficients(ShooterConstants.P, 0.0,
                ShooterConstants.D, ShooterConstants.F));
    }

    /** Spins to the target RPM; coasts when it ends. */
    public Command run() {
        return Command.build()
            .setExecute(() -> {
                running = true;
                holdVelocity(targetRpm);
            })
            .setEnd(endCondition -> {
                coast();
                running = false;
            })
            .requiring(motor);
    }

    /**
     * Keeps the wheel at IDLE_FRACTION of the target RPM, so the next shot starts most of the way
     * up. Coasts down to the idle speed instead of braking to it, and coasts again if the idle
     * speed drops well below the wheel (the target follows the distance to the hive).
     */
    public Command idle() {
        return Command.build()
            .setStart(() -> holdingIdle = false)
            .setExecute(() -> {
                double idleRpm = idleRpm();
                double rpm = getRpm();
                if (holdingIdle && rpm > idleRpm + ShooterConstants.IDLE_COAST_MARGIN_RPM) {
                    holdingIdle = false;
                } else if (!holdingIdle && rpm <= idleRpm) {
                    holdingIdle = true;
                }
                if (holdingIdle) {
                    holdVelocity(idleRpm);
                } else {
                    coast();
                }
            })
            .setEnd(endCondition -> coast())
            .requiring(motor);
    }

    /**
     * Open-loop 100% duty with no velocity control, for measuring the flywheel's real loaded
     * top speed (the value LOADED_MAX_RPM should hold). Coasts when it ends.
     */
    public Command runFullPower() {
        return Command.build()
            .setExecute(() -> {
                running = true;
                fullPower = true;
                setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setPower(1.0);
            })
            .setEnd(endCondition -> {
                coast();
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
            coast();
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

    public double idleRpm() {
        return targetRpm * ShooterConstants.IDLE_FRACTION;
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

    private void holdVelocity(double wheelRpm) {
        setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setVelocity(rpmToTicksPerSecond(wheelRpm));
    }

    // Motor off and free-wheeling. The encoder still counts, so getRpm() keeps working.
    private void coast() {
        setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setPower(0);
    }

    // Only talks to the hub when the mode actually changes.
    private void setMode(DcMotor.RunMode newMode) {
        if (mode != newMode) {
            motor.setMode(newMode);
            mode = newMode;
        }
    }

    private static double rpmToTicksPerSecond(double wheelRpm) {
        double motorRpm = wheelRpm / ShooterConstants.WHEEL_RPM_PER_MOTOR_RPM;
        return motorRpm / 60.0 * ShooterConstants.TICKS_PER_REV;
    }
}
