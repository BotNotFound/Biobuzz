package org.firstinspires.ftc.teamcode.opmodes;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

// Hold a button to spin one drive motor forward. The buttons sit where the wheels do:
//   Y = front left   B = front right
//   X = back left    A = back right
// Every wheel should push the robot forward. If one spins backward, flip its direction in
// pedro/Constants.java. If the wrong wheel spins, the name in the hardware config is wrong.
@TeleOp(name = "Drive Motor Test", group = "util")
public class DriveMotorTest extends OpMode {
    private static final double POWER = 0.3;

    private DcMotor fl, fr, bl, br;

    @Override
    public void init() {
        fl = motor("FL", DcMotorSimple.Direction.FORWARD);
        fr = motor("FR", DcMotorSimple.Direction.REVERSE);
        bl = motor("BL", DcMotorSimple.Direction.FORWARD);
        br = motor("BR", DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void loop() {
        fl.setPower(gamepad1.y ? POWER : 0);
        fr.setPower(gamepad1.b ? POWER : 0);
        bl.setPower(gamepad1.x ? POWER : 0);
        br.setPower(gamepad1.a ? POWER : 0);

        telemetry.addLine("Y=FL  B=FR  X=BL  A=BR");
        telemetry.addData("encoders FL/FR/BL/BR", "%d / %d / %d / %d",
                fl.getCurrentPosition(), fr.getCurrentPosition(),
                bl.getCurrentPosition(), br.getCurrentPosition());
        telemetry.update();
    }

    private DcMotor motor(String name, DcMotorSimple.Direction direction) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(direction);
        return m;
    }
}
