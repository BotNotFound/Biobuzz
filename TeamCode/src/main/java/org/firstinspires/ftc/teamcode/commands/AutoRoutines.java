package org.firstinspires.ftc.teamcode.commands;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Constants.AutoConstants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/** Shared mechanism sequences for the autonomous OpModes. */
public class AutoRoutines {
    private final Intake intake;
    private final Transfer transfer;
    private final Shooter shooter;
    private final Turret turret;
    private final ElapsedTime shotTimer = new ElapsedTime();

    public AutoRoutines(Intake intake, Transfer transfer, Shooter shooter, Turret turret) {
        this.intake = intake;
        this.transfer = transfer;
        this.shooter = shooter;
        this.turret = turret;
    }

    public Command turretForward() {
        return turret.turnTo(AutoConstants.TURRET_FORWARD_DEGREES);
    }

    public Command turretBack() {
        return turret.turnTo(AutoConstants.TURRET_BACK_DEGREES);
    }

    public Command ballWait() {
        return waitMs(AutoConstants.BALL_WAIT_MS);
    }

    public Command matchloaderUp() {
        return intake.matchloaderUp();
    }

    public Command matchloaderDown() {
        return intake.matchloaderDown();
    }

    // Intake and transfer at hold power; the gate is untouched, so it stays closed.
    private Command hold() {
        return parallel(intake.run(AutoConstants.HOLD_POWER),
                transfer.run(AutoConstants.HOLD_POWER));
    }

    // Runs the route with intake and transfer at full power and the gate closed.
    public Command collect(Command route) {
        return deadline(route, parallel(intake.run(), transfer.run()));
    }

    // Runs the route with intake, transfer, and the matchloader down, raising it when done.
    public Command collectWithMatchloader(Command route) {
        return deadline(route, parallel(intake.run(), transfer.run(), intake.holdMatchloaderDown()));
    }

    // Drives while the shooter spins up (balls held at hold power, gate closed), then opens the
    // gate and shoots for SHOT_MS before spinning everything down and closing the gate.
    // minDriveMs keeps the spin-up phase at least that long even if the drive finishes sooner.
    public Command shootCycle(Command drive, double minDriveMs) {
        Command spinUp = deadline(parallel(drive, waitMs(minDriveMs)), hold());
        return deadline(sequential(spinUp, shoot()), shooter.run());
    }

    // Gate opens once the shooter reaches speed, or after GATE_TIMEOUT_MS regardless.
    private Command shoot() {
        return sequential(
                instant(shotTimer::reset),
                deadline(waitMs(AutoConstants.SHOT_MS),
                        parallel(intake.run(), transfer.runWhenGateOpen(),
                                transfer.gate(() -> shooter.atSpeed()
                                        || shotTimer.milliseconds() > AutoConstants.GATE_TIMEOUT_MS))));
    }
}
