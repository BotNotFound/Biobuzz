package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Alliance;

public abstract class Teleop extends OpMode {

    private final Alliance alliance;

    protected Teleop(Alliance alliance) {
        this.alliance = alliance;
    }

    private RobotContainer robot;

    @Override
    public void init() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) {
            telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());
        }
        robot = new RobotContainer(hardwareMap, gamepad1, gamepad2, alliance);
    }

    @Override
    public void start() {
        robot.getAutoPose();
    }
    @Override
    public void loop() {
        robot.update();

        Pose pose = robot.follower().pose();
        Shooter shooter = robot.shooter();

        telemetry.addData("mode", robot.modeName());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("x / y (in)", "%.1f / %.1f", pose.x(), pose.y());
        telemetry.addData("heading resets (START)", robot.headingResets());
        telemetry.addData("pose resets (both D-pad up)", robot.poseResets());
        telemetry.addData("turret mode", robot.isTurretHoldingZero() ? "HOLD 0" : "AUTO AIM");
        telemetry.addData("turret aims at hive", robot.aimedHiveName()
            + (robot.isAimingOtherHive() ? " (other alliance)" : " (own)"));
        telemetry.addData("turret target (deg)", "%.1f", robot.turret().getTargetAngle());
        telemetry.addData("shooter running", shooter.isRunning());
        telemetry.addData("shooter wheel rpm", Math.round(shooter.getRpm()));
        telemetry.addData("shooter target rpm", shooter.getTargetRpm());
        telemetry.addData("shooter motor rpm", Math.round(shooter.getMotorRpm()));
        telemetry.addData("shooter at speed", shooter.atSpeed());
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
