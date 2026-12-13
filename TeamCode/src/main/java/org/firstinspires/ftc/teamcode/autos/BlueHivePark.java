package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** RedHivePark mirrored for the Blue alliance. */
@Autonomous(name = "BlueHivePark", group = "Autonomous")
public class BlueHivePark extends RedHivePark {
    public BlueHivePark() {
        super(Alliance.BLUE);
    }
}
