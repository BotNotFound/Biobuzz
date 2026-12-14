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
import org.firstinspires.ftc.teamcode.Constants.IntakeConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.ShooterRpmTable;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.OpModeStorage;
import org.firstinspires.ftc.teamcode.util.PoseSync;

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
    private final Command lowerHiveAim;
    private final Command upperHiveAim;

    // Null until the first update, so the NONE mode's idle intake gets scheduled on the first loop.
    private Mode mode = null;
    private int headingResets = 0;
    private int poseResets = 0;
    private String startPoseSource = "not set";
    private boolean resetComboHeld = false;
    // Heading (radians) the robot had when START was last pressed. Only the field-centric drive
    // uses it, so the pose heading the turret aims with stays the true field heading.
    private double driveHeadingOffset = 0;
    private Command activeCommand = null;
    private boolean turretHoldingZero = true;
    // Which hive cell auto aim tracks: starts on the lower cell, Y switches to the upper one.
    private boolean aimingUpper = false;
    private Command runningAim = null;

    public RobotContainer(HardwareMap hardwareMap, Gamepad driver, Gamepad operator) {
        this.driver = driver;
        this.operator = operator;

        Scheduler.reset();
        follower = org.firstinspires.ftc.teamcode.pedro.Constants.create(hardwareMap);
        intake = new Intake(hardwareMap);
        transfer = new Transfer(hardwareMap);
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        lowerHiveAim = turret.aimAt(follower::pose, FieldConstants.HIVE_LOWER);
        upperHiveAim = turret.aimAt(follower::pose, FieldConstants.HIVE_UPPER);
        // By default, hold 0 degrees; X toggles between holding 0 and tracking the hive.
        applyTurretMode();
    }

    public void update() {
        updateDrive();
        updateMechanisms();
        // Shooter speed follows the distance to the aimed hive cell (tunable in FTC Dashboard).
        shooter.setTargetRpm(ShooterRpmTable.rpmFor(distanceToHive()));
        Scheduler.execute();
        // Keep the pose saved, so a restarted TeleOp continues from here, not the auto's end.
        OpModeStorage.remember(follower.pose());
    }

    /** Inches from the robot's center to the hive cell the turret aims at. */
    public double distanceToHive() {
        Pose hive = aimingUpper ? FieldConstants.HIVE_UPPER : FieldConstants.HIVE_LOWER;
        Pose pose = follower.pose();
        return Math.hypot(hive.x() - pose.x(), hive.y() - pose.y());
    }

    public void stop() {
        // Cancel directly: switching to NONE would start the idle intake.
        if (activeCommand != null) {
            activeCommand.cancel();
            activeCommand = null;
        }
        mode = null;
        Scheduler.execute();
        OpModeStorage.persist(follower.pose());
    }

    /** Where TeleOp's start pose came from: the last auto, or the default. */
    public String startPoseSource() {
        return startPoseSource;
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

    public String aimedHiveCell() {
        return aimingUpper ? "UPPER" : "LOWER";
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
        return mode == null ? "NONE" : mode.name();
    }

    // Controller 1: left stick = motion, right stick = rotation, both field centric.
    //   START: re-zero the drive direction. Face the robot straight away from the driver, then press
    //   it. This does not change the robot pose, so the turret aim is unaffected.
    //   D-pad up on BOTH controllers: reset the pose to the corner (see updatePoseReset)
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

        follower.manual(limitSpeed(powers));
        follower.update();
    }

    // Caps every wheel at DRIVE_SPEED. Each mecanum wheel gets forward +/- strafe +/- turn, and
    // Pedro only scales the wheels down when one goes over 1.0 -- so scaling the stick inputs
    // alone let driving while turning, or at an angle to the robot, still reach 100%. The
    // largest wheel power is |forward| + |strafe| + |turn|, so scale by that.
    private static DrivePowers limitSpeed(DrivePowers powers) {
        double largestWheel = Math.abs(powers.forward()) + Math.abs(powers.strafe())
                + Math.abs(powers.turn());
        double scale = ControlConstants.DRIVE_SPEED / Math.max(1.0, largestWheel);
        return new DrivePowers(powers.forward() * scale, powers.strafe() * scale,
                powers.turn() * scale);
    }

    // Both controllers must hold D-pad up; the reset happens once when the second one is pressed.
    // The robot must be in the bottom left corner facing straight up the field.
    private void updatePoseReset() {
        boolean combo = driver.dpad_up && operator.dpad_up;
        if (combo && !resetComboHeld) {
            Pose target = FieldConstants.RESET_POSE;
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
    //   Y: Switch turret aim between the lower and upper hive cell
    // If several are held, the first one listed above wins.
    private void updateMechanisms() {
        if (operator.xWasPressed()) {
            turretHoldingZero = !turretHoldingZero;
            applyTurretMode();
        }

        if (operator.yWasPressed()) {
            aimingUpper = !aimingUpper;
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

    // Puts the turret in the state the flags describe: holding 0, or tracking a hive cell.
    private void applyTurretMode() {
        if (runningAim != null) {
            runningAim.cancel();
            runningAim = null;
        }
        if (turretHoldingZero) {
            turret.turnTo(0).schedule();
        } else {
            runningAim = aimingUpper ? upperHiveAim : lowerHiveAim;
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
            // Whenever RT isn't held the flywheel idles (coasting down to it, never braking), so
            // the next shot starts most of the way up.
            case INTAKE:
                activeCommand = parallel(intake.run(), transfer.run(), shooter.idle());
                break;
            case OUTTAKE:
                activeCommand = parallel(intake.reverse(), transfer.reverse(), shooter.idle());
                break;
            case SHOOT:
                // Intake at normal power until the gate opens, then at shooting power.
                activeCommand = parallel(intake.run(this::shootingIntakePower),
                        transfer.runWhenGateOpen(), shooter.run(),
                        transfer.gate(shooter::atSpeed));
                break;
            case NONE:
                // Just driving: keep the intake turning slowly.
                activeCommand = parallel(intake.run(IntakeConstants.IDLE_POWER), shooter.idle());
                break;
        }

        if (activeCommand != null) {
            activeCommand.schedule();
        }
    }

    private double shootingIntakePower() {
        return transfer.isGateOpen() ? IntakeConstants.SHOOT_POWER : IntakeConstants.RUN_POWER;
    }

    public void getAutoPose() {
        Pose autoPose = OpModeStorage.load();
        if (autoPose == null) {
            autoPose = FieldConstants.DEFAULT_START;
            startPoseSource = "DEFAULT (" + OpModeStorage.lastLoadSource() + ")";
        } else {
            startPoseSource = String.format("SAVED from %s (%.1f, %.1f, %.0f deg)",
                    OpModeStorage.lastLoadSource(), autoPose.x(), autoPose.y(),
                    Math.toDegrees(autoPose.heading()));
        }
        if (!PoseSync.apply(follower, autoPose)) {
            startPoseSource += " - NOT ACCEPTED by Pinpoint";
        }
    }
}
