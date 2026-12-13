package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

/** RedAltFlowerShoot mirrored for the Blue alliance. */
@Autonomous(name = "BlueAltFlowerShoot", group = "Autonomous")
public class BlueAltFlowerShoot extends RedAltFlowerShoot {
    public BlueAltFlowerShoot() {
        super(Alliance.BLUE);
    }
}
