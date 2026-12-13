package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** RedHiveShoot mirrored for the Blue alliance. */
@Autonomous(name = "BlueHiveShoot", group = "Autonomous")
public class BlueHiveShoot extends RedHiveShoot {
    public BlueHiveShoot() {
        super(Alliance.BLUE);
    }
}
