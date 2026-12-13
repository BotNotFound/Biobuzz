package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.util.Alliance;
import org.firstinspires.ftc.teamcode.util.FieldGeometry;

/**
 * Base for autos written in Red coordinates. A Blue subclass passes Alliance.BLUE and every pose
 * built with p() is mirrored across the field.
 */
public abstract class AllianceAuto extends LinearOpMode {
    private final PoseFactory poseFactory = PoseFactory.degrees();
    protected final Alliance alliance;

    protected AllianceAuto(Alliance alliance) {
        this.alliance = alliance;
    }

    protected Pose p(double x, double y, double headingDegrees) {
        Pose pose = poseFactory.of(x, y, headingDegrees);
        return alliance == Alliance.BLUE ? FieldGeometry.mirror(pose) : pose;
    }
}
