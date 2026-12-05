package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.Constants.TransferConstants;

import static com.pedropathing.ivy.commands.Commands.instant;

public class Transfer {
    private final DcMotor motor;
    private final Servo gate;

    public Transfer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, TransferConstants.MOTOR_NAME);
        gate = hardwareMap.get(Servo.class, TransferConstants.GATE_SERVO_NAME);
        gate.setPosition(TransferConstants.GATE_ENABLED_POSITION);
    }

    // Gate stays enabled (blocking) until the shooter first reaches speed, then latches
    // disabled (open) so RPM dips from the PID don't re-close it. Re-enables when the command ends.
    public Command gate(BooleanSupplier shooterAtSpeed) {
        final boolean[] latched = {false};
        return Command.build()
                .setExecute(() -> {
                    if (!latched[0] && shooterAtSpeed.getAsBoolean()) {
                        latched[0] = true;
                    }
                    gate.setPosition(latched[0]
                            ? TransferConstants.GATE_DISABLED_POSITION
                            : TransferConstants.GATE_ENABLED_POSITION);
                })
                .setEnd(endCondition -> {
                    latched[0] = false;
                    gate.setPosition(TransferConstants.GATE_ENABLED_POSITION);
                })
                .requiring(gate);
    }

    public Command run() {
        return Command.build()
                .setExecute(() -> motor.setPower(TransferConstants.RUN_POWER))
                .setEnd(endCondition -> motor.setPower(0))
                .requiring(motor);
    }

    public Command reverse() {
        return Command.build()
                .setExecute(() -> motor.setPower(TransferConstants.REVERSE_POWER))
                .setEnd(endCondition -> motor.setPower(0))
                .requiring(motor);
    }

    public Command stop() {
        return instant(() -> motor.setPower(0)).requiring(motor);
    }
}
