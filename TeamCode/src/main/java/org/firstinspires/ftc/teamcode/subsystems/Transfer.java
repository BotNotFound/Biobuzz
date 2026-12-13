package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.function.BooleanSupplier;
import org.firstinspires.ftc.teamcode.Constants.TransferConstants;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

public class Transfer {
    private final DcMotor motor;
    private final Servo gate;
    private boolean gateLatched = false;

    public Transfer(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, TransferConstants.MOTOR_NAME);
        gate = hardwareMap.get(Servo.class, TransferConstants.GATE_SERVO_NAME);
        gate.setPosition(TransferConstants.GATE_ENABLED_POSITION);
    }

    // Gate stays enabled (blocking) until the shooter first reaches speed, then latches
    // disabled (open) so RPM dips from the PID don't re-close it. Re-enables when the command ends.
    public Command gate(BooleanSupplier shooterAtSpeed) {
        return Command.build()
                .setExecute(() -> {
                    if (!gateLatched && shooterAtSpeed.getAsBoolean()) {
                        gateLatched = true;
                        gate.setPosition(TransferConstants.GATE_DISABLED_POSITION);
                    }
                })
                .setEnd(endCondition -> {
                    gateLatched = false;
                    gate.setPosition(TransferConstants.GATE_ENABLED_POSITION);
                })
                .requiring(gate);
    }

    public boolean isGateOpen() {
        return gateLatched;
    }

    public Command run() {
        return run(TransferConstants.RUN_POWER);
    }

    /** Waits until the gate has opened, then runs the transfer at shooting power. */
    public Command runWhenGateOpen() {
        return sequential(waitUntil(this::isGateOpen), run(TransferConstants.SHOOT_POWER));
    }

    public Command run(double power) {
        return Command.build()
                .setExecute(() -> motor.setPower(power))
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
