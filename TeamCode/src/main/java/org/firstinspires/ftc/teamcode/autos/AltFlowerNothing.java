package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Starts at AltFlowerPark's start pose and does nothing. The pose is still saved at the end, so
 * TeleOp begins from the right place.
 */
@Autonomous(name = "AltFlowerNothing", group = "Autonomous")
public class AltFlowerNothing extends AltFlowerPark {
    @Override
    public Command autoRoutine() {
        return instant(() -> { });
    }
}
