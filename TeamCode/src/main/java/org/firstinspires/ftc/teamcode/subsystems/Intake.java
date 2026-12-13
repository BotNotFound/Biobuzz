package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.Constants.IntakeConstants;

import static com.pedropathing.ivy.commands.Commands.instant;

public class Intake {
    private final DcMotor motor;
    private final Servo matchloader;
    private boolean matchloaderDown = false;

    public Intake(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotor.class, IntakeConstants.MOTOR_NAME);
        motor.setDirection(IntakeConstants.DIRECTION);

        matchloader = hardwareMap.get(Servo.class, IntakeConstants.MATCHLOADER_SERVO_NAME);
        if (matchloader instanceof PwmControl) {
            ((PwmControl) matchloader).setPwmRange(new PwmControl.PwmRange(
                    IntakeConstants.MATCHLOADER_MIN_PULSE_US,
                    IntakeConstants.MATCHLOADER_MAX_PULSE_US));
        }
        setMatchloaderDown(false);
    }

    public Command run() {
        return run(IntakeConstants.RUN_POWER);
    }

    public Command run(double power) {
        return Command.build()
            .setExecute(() -> motor.setPower(power))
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

    public Command matchloaderUp() {
        return instant(() -> setMatchloaderDown(false)).requiring(matchloader);
    }

    public Command matchloaderDown() {
        return instant(() -> setMatchloaderDown(true)).requiring(matchloader);
    }

    public Command toggleMatchloader() {
        return instant(() -> setMatchloaderDown(!matchloaderDown)).requiring(matchloader);
    }

    /** Keeps the matchloader down while scheduled and raises it back up when cancelled/ended. */
    public Command holdMatchloaderDown() {
        return Command.build()
            .setExecute(() -> setMatchloaderDown(true))
            .setEnd(endCondition -> setMatchloaderDown(false))
            .requiring(matchloader);
    }

    public boolean isMatchloaderDown() {
        return matchloaderDown;
    }

    private void setMatchloaderDown(boolean down) {
        matchloaderDown = down;
        matchloader.setPosition(down
                ? IntakeConstants.MATCHLOADER_DOWN_POSITION
                : IntakeConstants.MATCHLOADER_UP_POSITION);
    }
}
