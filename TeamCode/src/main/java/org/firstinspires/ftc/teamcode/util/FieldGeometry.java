package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.teamcode.Constants.FieldConstants;

public class FieldGeometry {
    /** Mirrors a Red-alliance pose across the field's vertical centerline to the Blue side. */
    public static Pose mirror(Pose pose) {
        return new Pose(FieldConstants.FIELD_SIZE - pose.x(), pose.y(), Math.PI - pose.heading());
    }
}
