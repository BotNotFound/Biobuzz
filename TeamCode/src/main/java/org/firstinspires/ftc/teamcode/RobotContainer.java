package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.groups.Groups.parallel;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants.ControlConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

public class RobotContainer {
    private enum Mode {
        NONE,
        INTAKE_FORWARD,
        INTAKE_REVERSE,
        INTAKE_TRANSFER_SHOOTER,
        REVERSE_TRANSFER_INTAKE
    }

    private final Gamepad driver;
    private final Gamepad operator;

    private final Follower follower;
    private final Intake intake;
    private final Transfer transfer;
    private final Shooter shooter;

    private Mode mode = Mode.NONE;
    private Command activeCommand = null;

    public RobotContainer(HardwareMap hardwareMap, Gamepad driver, Gamepad operator) {
        this.driver = driver;
        this.operator = operator;

        Scheduler.reset();
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
    }

    public void update() {
        updateDrive();
        updateMechanisms();
        Scheduler.execute();
    }

    public void stop() {
        setMode(Mode.NONE);
        Scheduler.execute();
    }

    public Follower follower() {
        return follower;
    }

    // Controller 1: left stick = motion, right stick = rotation, both field centric.
    private void updateDrive() {
        DrivePowers powers = ManualDrive.fieldCentric(
                -driver.left_stick_y,
                driver.left_stick_x,
                driver.right_stick_x,
                follower.pose().heading()
        );

        follower.manual(powers);
        follower.update();
    }

    // Controller 2:
    //   RT: intake, transfer and shooter    RB: reverse transfer and intake
    //   LT: intake forward                  LB: intake reverse
    // If several are held, the first one listed above wins.
    private void updateMechanisms() {
        boolean rightTrigger = operator.right_trigger > ControlConstants.TRIGGER_THRESHOLD;
        boolean leftTrigger = operator.left_trigger > ControlConstants.TRIGGER_THRESHOLD;

        Mode desired;
        if (rightTrigger) {
            desired = Mode.INTAKE_TRANSFER_SHOOTER;
        } else if (operator.right_bumper) {
            desired = Mode.REVERSE_TRANSFER_INTAKE;
        } else if (leftTrigger) {
            desired = Mode.INTAKE_FORWARD;
        } else if (operator.left_bumper) {
            desired = Mode.INTAKE_REVERSE;
        } else {
            desired = Mode.NONE;
        }

        setMode(desired);
    }

    private void setMode(Mode desired) {
        if (desired == mode) {
            return;
        }
        mode = desired;

        if (activeCommand != null) {
            activeCommand.cancel();
            activeCommand = null;
        }

        switch (desired) {
            case INTAKE_FORWARD:
                activeCommand = intake.run();
                break;
            case INTAKE_REVERSE:
                activeCommand = intake.reverse();
                break;
            case INTAKE_TRANSFER_SHOOTER:
                activeCommand = parallel(intake.run(), transfer.run(), shooter.run());
                break;
            case REVERSE_TRANSFER_INTAKE:
                activeCommand = parallel(transfer.reverse(), intake.reverse());
                break;
            default:
                break;
        }

        if (activeCommand != null) {
            activeCommand.schedule();
        }
    }
}
