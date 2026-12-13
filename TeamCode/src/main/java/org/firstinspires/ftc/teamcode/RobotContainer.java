package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.groups.Groups.parallel;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.Constants.ControlConstants;
import org.firstinspires.ftc.teamcode.Constants.FieldConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;

public class RobotContainer {
    private enum Mode {
        NONE,
        INTAKE,
        OUTTAKE,
        SHOOT
    }

    private final Gamepad driver;
    private final Gamepad operator;

    private final Follower follower;
    private final Intake intake;
    private final Transfer transfer;
    private final Shooter shooter;
    private final Turret turret;
    private final Command turretAimCommand;

    private Mode mode = Mode.NONE;
    private int headingResets = 0;
    private Command activeCommand = null;
    private boolean turretHoldingZero = true;

    public RobotContainer(HardwareMap hardwareMap, Gamepad driver, Gamepad operator) {
        this.driver = driver;
        this.operator = operator;

        Scheduler.reset();
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        turretAimCommand = turret.aimAt(follower::pose, FieldConstants.HIVE_TARGET);
        // By default, hold 0 degrees; X toggles between holding 0 and tracking the hive (operating normally).
        turret.turnTo(0).schedule();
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

    public int headingResets() {
        return headingResets;
    }

    public boolean isTurretHoldingZero() {
        return turretHoldingZero;
    }

    public Follower follower() {
        return follower;
    }

    public Intake intake() {
        return intake;
    }

    public Shooter shooter() {
        return shooter;
    }

    public Turret turret() {
        return turret;
    }

    public String modeName() {
        return mode.name();
    }

    // Controller 1: left stick = motion, right stick = rotation, both field centric.
    //   START: reset heading. Face the robot straight away from the driver, then press it.
    private void updateDrive() {
        if (driver.startWasPressed()) {
            Pose pose = follower.pose();
            follower.setPose(new Pose(pose.x(), pose.y(), 0));
            headingResets++;
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -driver.left_stick_y,
                -driver.left_stick_x,
                -driver.right_stick_x,
                follower.pose().heading()
        );

        follower.manual(powers);
        follower.update();
    }

    // Controller 2:
    //   RT: Shoot
    //   LT: Intake                 LB: Outtake
    //   A: Flip turret 180 degrees
    //   B: Toggle matchloader up / down
    //   X: Toggle turret hold 0 / normal operation
    // If several are held, the first one listed above wins.
    private void updateMechanisms() {
        if (operator.xWasPressed()) {
            turretHoldingZero = !turretHoldingZero;
            if (turretHoldingZero) {
                turretAimCommand.cancel();
                turret.turnTo(0).schedule();
            } else {
                turretAimCommand.schedule();
            }
        }

        if (operator.aWasPressed()) {
            turret.flip();
        }

        if (operator.bWasPressed()) {
            intake.toggleMatchloader().schedule();
        }

        Mode desired;
        if (operator.right_trigger_pressed) {
            desired = Mode.SHOOT;
        } else if (operator.left_trigger_pressed) {
            desired = Mode.INTAKE;
        } else if (operator.left_bumper) {
            desired = Mode.OUTTAKE;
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
            case INTAKE:
                activeCommand = parallel(intake.run(), transfer.run());
                break;
            case OUTTAKE:
                activeCommand = intake.reverse();
                break;
            case SHOOT:
                activeCommand = parallel(intake.run(), transfer.runWhenGateOpen(), shooter.run(),
                        transfer.gate(shooter::atSpeed));
                break;
            default:
                break;
        }

        if (activeCommand != null) {
            activeCommand.schedule();
        }
    }

    public void getAutoPose() {
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();
    }

    public void setAutoPose() {
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
