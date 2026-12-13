package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Starts at LeftPark's start pose and does nothing. The pose is still saved at the end, so
 * TeleOp begins from the right place.
 */
@Autonomous(name = "LeftNothing", group = "Autonomous")
public class LeftNothing extends LeftPark {
    @Override
    public Command autoRoutine() {
        return instant(() -> { });
    }
}
