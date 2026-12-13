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
import org.firstinspires.ftc.teamcode.util.Alliance;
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
    private final Command redHiveAim;
    private final Command blueHiveAim;
    private final Alliance alliance;

    private Mode mode = Mode.NONE;
    private int headingResets = 0;
    private int poseResets = 0;
    private boolean resetComboHeld = false;
    // Heading (radians) the robot had when START was last pressed. Only the field-centric drive
    // uses it, so the pose heading the turret aims with stays the true field heading.
    private double driveHeadingOffset = 0;
    private Command activeCommand = null;
    private boolean turretHoldingZero = true;
    // The hive auto aim tracks: starts as the own alliance's, Y switches to the other.
    private Alliance aimTarget;
    private Command runningAim = null;

    public RobotContainer(HardwareMap hardwareMap, Gamepad driver, Gamepad operator,
                          Alliance alliance) {
        this.alliance = alliance;
        this.driver = driver;
        this.operator = operator;

        Scheduler.reset();
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        redHiveAim = turret.aimAt(follower::pose, FieldConstants.RED_HIVE);
        blueHiveAim = turret.aimAt(follower::pose, FieldConstants.BLUE_HIVE);
        aimTarget = alliance;
        // By default, hold 0 degrees; X toggles between holding 0 and tracking the hive.
        applyTurretMode();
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

    public int poseResets() {
        return poseResets;
    }

    public int headingResets() {
        return headingResets;
    }

    public boolean isTurretHoldingZero() {
        return turretHoldingZero;
    }

    public boolean isAimingOtherHive() {
        return aimTarget != alliance;
    }

    public String aimedHiveName() {
        return aimTarget.name();
    }

    public Follower follower() {
        return follower;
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
    //   START: re-zero the drive direction. Face the robot straight away from the driver, then press
    //   it. This does not change the robot pose, so the turret aim is unaffected.
    //   D-pad up on BOTH controllers: reset the pose to the alliance corner (see updatePoseReset)
    private void updateDrive() {
        updatePoseReset();

        if (driver.startWasPressed()) {
            driveHeadingOffset = follower.pose().heading();
            headingResets++;
        }

        DrivePowers powers = ManualDrive.fieldCentric(
                -driver.left_stick_y,
                -driver.left_stick_x,
                -driver.right_stick_x,
                follower.pose().heading() - driveHeadingOffset
        );

        follower.manual(powers);
        follower.update();
    }

    // Both controllers must hold D-pad up; the reset happens once when the second one is pressed.
    // The robot must be in its alliance corner with the intake facing the hives.
    private void updatePoseReset() {
        boolean combo = driver.dpad_up && operator.dpad_up;
        if (combo && !resetComboHeld) {
            Pose target = alliance.pick(FieldConstants.RED_RESET_POSE, FieldConstants.BLUE_RESET_POSE);
            // Keep the field-centric drive feeling the same: the pose heading jumps, so shift the
            // drive offset by the same amount.
            driveHeadingOffset += target.heading() - follower.pose().heading();
            follower.setPose(target);
            poseResets++;
        }
        resetComboHeld = combo;
    }

    // Controller 2:
    //   RT: Shoot
    //   LT: Intake                 LB: Outtake
    //   A: Flip turret 180 degrees
    //   X: Toggle turret hold 0 / auto aim
    //   Y: Switch turret aim between own alliance hive and the other hive
    // If several are held, the first one listed above wins.
    private void updateMechanisms() {
        if (operator.xWasPressed()) {
            turretHoldingZero = !turretHoldingZero;
            applyTurretMode();
        }

        if (operator.yWasPressed()) {
            aimTarget = aimTarget.other();
            applyTurretMode();
        }

        if (operator.aWasPressed()) {
            turret.flip();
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

    // Puts the turret in the state the flags describe: holding 0, or tracking aimTarget's hive.
    private void applyTurretMode() {
        if (runningAim != null) {
            runningAim.cancel();
            runningAim = null;
        }
        if (turretHoldingZero) {
            turret.turnTo(0).schedule();
        } else {
            runningAim = aimTarget.pick(redHiveAim, blueHiveAim);
            runningAim.schedule();
        }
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
                activeCommand = parallel(intake.reverse(), transfer.reverse());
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
        Pose autoPose = OpModeStorage.autonomousEndPose;
        if (autoPose == null) {
            autoPose = alliance.pick(FieldConstants.RED_DEFAULT_START,
                    FieldConstants.BLUE_DEFAULT_START);
        }
        follower.setPose(autoPose);
        follower.update();
    }

    public void setAutoPose() {
        OpModeStorage.autonomousEndPose = follower.pose();
    }
}
