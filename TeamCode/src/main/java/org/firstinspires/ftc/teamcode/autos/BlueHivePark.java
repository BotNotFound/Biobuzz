package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RedHivePark mirrored for the Blue alliance. */
@Autonomous(name = "BlueHivePark", group = "Autonomous")
public class BlueHivePark extends RedHivePark {
    public BlueHivePark() {
        super(true);
    }
}
