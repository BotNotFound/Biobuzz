package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RedHiveShoot mirrored for the Blue alliance. */
@Autonomous(name = "BlueHiveShoot", group = "Autonomous")
public class BlueHiveShoot extends RedHiveShoot {
    public BlueHiveShoot() {
        super(true);
    }
}
