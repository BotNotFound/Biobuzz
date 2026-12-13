package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** RedFlowerPark mirrored for the Blue alliance. */
@Autonomous(name = "BlueFlowerPark", group = "Autonomous")
public class BlueFlowerPark extends RedFlowerPark {
    public BlueFlowerPark() {
        super(Alliance.BLUE);
    }
}
