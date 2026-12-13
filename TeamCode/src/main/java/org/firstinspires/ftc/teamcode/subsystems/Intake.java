package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.Constants.IntakeConstants;

import java.util.function.DoubleSupplier;

import static com.pedropathing.ivy.commands.Commands.instant;

public class Intake {
    private final DcMotor motor;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, IntakeConstants.MOTOR_NAME);
        motor.setDirection(IntakeConstants.DIRECTION);
    }

    public Command run() {
        return run(IntakeConstants.RUN_POWER);
    }

    public Command run(double power) {
        return run(() -> power);
    }

    /** Runs at a power read every loop, so it can change while the command runs. */
    public Command run(DoubleSupplier power) {
        return Command.build()
            .setExecute(() -> motor.setPower(power.getAsDouble()))
            .setEnd(endCondition -> motor.setPower(0))
            .requiring(motor);
    }

    public Command reverse() {
        return Command.build()
            .setExecute(() -> motor.setPower(IntakeConstants.REVERSE_POWER))
            .setEnd(endCondition -> motor.setPower(0))
            .requiring(motor);
    }

    public Command stop() {
        return instant(() -> motor.setPower(0)).requiring(motor);
    }
}
