package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

public class OpModeStorage {
    // Null until an autonomous has finished; TeleOp then falls back to its default start pose.
    public static Pose autonomousEndPose = null;
}