package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** RedAltFlowerPark mirrored for the Blue alliance. */
@Autonomous(name = "BlueAltFlowerPark", group = "Autonomous")
public class BlueAltFlowerPark extends RedAltFlowerPark {
    public BlueAltFlowerPark() {
        super(Alliance.BLUE);
    }
}
