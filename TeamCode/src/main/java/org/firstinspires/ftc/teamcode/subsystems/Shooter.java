package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants.ShooterConstants;

import static com.pedropathing.ivy.commands.Commands.instant;

public class Shooter {
    private final DcMotor motor;

    public Shooter(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, ShooterConstants.MOTOR_NAME);
    }

    // Placeholder until PIDF velocity control is added — currently just runs at a fixed power,
    // matching ShooterToggleOpMode's behavior.
    public Command run() {
        return Command.build()
            .setExecute(() -> motor.setPower(ShooterConstants.RUN_POWER))
            .setEnd(endCondition -> motor.setPower(0))
            .requiring(motor);
    }

    public Command stop() {
        return instant(() -> motor.setPower(0)).requiring(motor);
    }

    // Toggle lets a single button edge flip between run()/stop() without the OpMode tracking
    // last-button-state itself, replacing ShooterToggleOpMode's lastA/running fields.
    public Command toggle() {
        return isRunning() ? stop() : run();
    }

    public boolean isRunning() {
        return motor.getPower() != 0;
    }
}
