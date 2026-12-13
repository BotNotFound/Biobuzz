package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Sets the follower's pose and confirms it took. Right after an OpMode builds the Pinpoint
 * localizer (which recalibrates its IMU), the Pinpoint can drop a single setPosition, leaving the
 * pose at 0,0. This keeps writing the pose until it reads back, for up to TIMEOUT_MS.
 */
public final class PoseSync {
    private static final double TIMEOUT_MS = 1000;
    private static final long RETRY_MS = 20;
    private static final double POSITION_TOLERANCE_IN = 0.5;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(2);

    private PoseSync() {
    }

    /** Returns true once the follower reads back the pose, false if it never did. */
    public static boolean apply(Follower follower, Pose pose) {
        ElapsedTime timer = new ElapsedTime();
        while (true) {
            follower.setPose(pose);
            follower.update();
            if (matches(follower.pose(), pose)) return true;
            if (timer.milliseconds() > TIMEOUT_MS) return false;
            try {
                Thread.sleep(RETRY_MS);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                return false;
            }
        }
    }

    private static boolean matches(Pose actual, Pose expected) {
        double headingError = Math.IEEEremainder(actual.heading() - expected.heading(), 2 * Math.PI);
        return Math.hypot(actual.x() - expected.x(), actual.y() - expected.y()) < POSITION_TOLERANCE_IN
            && Math.abs(headingError) < HEADING_TOLERANCE_RAD;
    }
}
