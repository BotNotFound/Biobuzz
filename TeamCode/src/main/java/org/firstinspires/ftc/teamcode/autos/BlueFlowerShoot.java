package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/** RedFlowerShoot mirrored for the Blue alliance. */
@Autonomous(name = "BlueFlowerShoot", group = "Autonomous")
public class BlueFlowerShoot extends RedFlowerShoot {
    public BlueFlowerShoot() {
        super(true);
    }
}
