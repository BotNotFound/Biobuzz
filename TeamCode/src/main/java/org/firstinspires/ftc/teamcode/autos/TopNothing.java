package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Starts at TopPark's start pose and does nothing. The pose is still saved at the end, so
 * TeleOp begins from the right place.
 */
@Autonomous(name = "TopNothing", group = "Autonomous")
public class TopNothing extends TopPark {
    @Override
    public Command autoRoutine() {
        return instant(() -> { });
    }
}
