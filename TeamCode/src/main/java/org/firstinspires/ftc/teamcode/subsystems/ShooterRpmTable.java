package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;

import org.firstinspires.ftc.teamcode.util.InterpLUT;

/**
 * Shooter wheel RPM by distance (inches, robot center to the aimed hive cell). Every field is
 * editable live in FTC Dashboard's Configuration tab; changes apply on the next loop.
 *
 * Tune: drive to a spot, read "distance to hive" in telemetry, adjust that row's RPM until shots
 * score. Between rows the RPM is interpolated; beyond the first/last row it holds that row's RPM.
 * Values tuned on the robot via FTC Dashboard.
 */
@Config
public class ShooterRpmTable {
    public static double MAX_RPM = 3400;

    public static double DIST_1 = 24;
    public static double RPM_1 = 2850;
    public static double DIST_2 = 43.2;
    public static double RPM_2 = 2900;
    public static double DIST_3 = 60;
    public static double RPM_3 = 2950;
    public static double DIST_4 = 75.3;
    public static double RPM_4 = 3000;
    public static double DIST_5 = 120;
    public static double RPM_5 = 3200;

    private ShooterRpmTable() {
    }

    public static double rpmFor(double distanceInches) {
        double rpm = InterpLUT.get(
            new double[] {DIST_1, DIST_2, DIST_3, DIST_4, DIST_5},
            new double[] {RPM_1, RPM_2, RPM_3, RPM_4, RPM_5},
            distanceInches);
        return Math.min(MAX_RPM, rpm);
    }
}
