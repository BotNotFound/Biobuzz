package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

/**
 * Starts at HivePark's start pose and does nothing. The pose is still saved at the end, so
 * TeleOp begins from the right place.
 */
@Autonomous(name = "HiveNothing", group = "Autonomous")
public class HiveNothing extends HivePark {
    @Override
    public Command autoRoutine() {
        return instant(() -> { });
    }
}
