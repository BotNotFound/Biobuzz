package org.firstinspires.ftc.teamcode.opmodes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Constants.IntakeConstants;
import org.firstinspires.ftc.teamcode.Constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.Constants.TransferConstants;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.CurrentMonitor;

@TeleOp(name = "TeleOp")
public class Teleop extends OpMode {

    private RobotContainer robot;
    // FTC Dashboard only (not the Driver Station); null when Dashboard isn't running.
    private Telemetry dashboardTelemetry;
    private CurrentMonitor currents;

    @Override
    public void init() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        if (dashboard != null) {
            dashboardTelemetry = dashboard.getTelemetry();
            telemetry = new MultipleTelemetry(telemetry, dashboardTelemetry);
            // Drive motor names match pedro/Constants.drivetrainConfig.
            currents = new CurrentMonitor(hardwareMap, "FL", "FR", "BL", "BR",
                    ShooterConstants.MOTOR_NAME, IntakeConstants.MOTOR_NAME,
                    TransferConstants.MOTOR_NAME);
        }
        robot = new RobotContainer(hardwareMap, gamepad1, gamepad2);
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

        telemetry.addData("start pose from", robot.startPoseSource());
        telemetry.addData("mode", robot.modeName());
        telemetry.addData("heading (deg)", "%.1f", Math.toDegrees(pose.heading()));
        telemetry.addData("x / y (in)", "%.1f / %.1f", pose.x(), pose.y());
        telemetry.addData("heading resets (START)", robot.headingResets());
        telemetry.addData("pose resets (both D-pad up)", robot.poseResets());
        telemetry.addData("turret mode", robot.isTurretHoldingZero() ? "HOLD 0" : "AUTO AIM");
        telemetry.addData("turret aims at hive cell", robot.aimedHiveCell());
        telemetry.addData("turret target (deg)", "%.1f", robot.turret().getTargetAngle());
        telemetry.addData("shooter running", shooter.isRunning());
        telemetry.addData("shooter wheel rpm", Math.round(shooter.getRpm()));
        telemetry.addData("distance to hive (in)", "%.1f", robot.distanceToHive());
        telemetry.addData("shooter target rpm", shooter.getTargetRpm());
        telemetry.addData("shooter idle rpm (RT released)", Math.round(shooter.idleRpm()));
        telemetry.addData("shooter motor rpm", Math.round(shooter.getMotorRpm()));
        telemetry.addData("shooter at speed", shooter.atSpeed());
        if (currents != null) {
            // Added to Dashboard's telemetry only; telemetry.update() sends it with the rest.
            currents.addTo(dashboardTelemetry);
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.stop();
    }
}
