package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Motor current draw, total hub current and battery voltage, for finding what drains the battery.
 * Each current read is its own hub transaction (not part of a bulk read), so they are refreshed
 * every REFRESH_MS instead of every loop to keep the control loop fast.
 *
 * "not motors" is the hubs' total minus the listed motors: servos (e.g. the turret), sensors and
 * the hubs themselves. If it is large while just driving, something other than a motor is drawing.
 */
public class CurrentMonitor {
    private static final double REFRESH_MS = 250;

    private final Map<String, DcMotorEx> motors = new LinkedHashMap<>();
    private final Map<String, Double> amps = new LinkedHashMap<>();
    private final List<LynxModule> hubs;
    private final VoltageSensor battery;
    private final ElapsedTime sinceRefresh = new ElapsedTime();
    private double volts = 0;
    private double minVolts = Double.MAX_VALUE;
    private double hubAmps = 0;
    private boolean read = false;

    public CurrentMonitor(HardwareMap hardwareMap, String... motorNames) {
        for (String name : motorNames) {
            motors.put(name, hardwareMap.get(DcMotorEx.class, name));
        }
        hubs = hardwareMap.getAll(LynxModule.class);
        battery = hardwareMap.voltageSensor.iterator().next();
    }

    /** Adds the readings to the given telemetry, re-reading the hardware at most every REFRESH_MS. */
    public void addTo(Telemetry telemetry) {
        if (!read || sinceRefresh.milliseconds() >= REFRESH_MS) {
            for (Map.Entry<String, DcMotorEx> motor : motors.entrySet()) {
                amps.put(motor.getKey(), motor.getValue().getCurrent(CurrentUnit.AMPS));
            }
            hubAmps = 0;
            for (LynxModule hub : hubs) {
                hubAmps += hub.getCurrent(CurrentUnit.AMPS);
            }
            volts = battery.getVoltage();
            minVolts = Math.min(minVolts, volts);
            sinceRefresh.reset();
            read = true;
        }
        double total = 0;
        for (Map.Entry<String, Double> entry : amps.entrySet()) {
            telemetry.addData("current " + entry.getKey() + " (A)", "%.2f", entry.getValue());
            total += entry.getValue();
        }
        telemetry.addData("current total motors (A)", "%.2f", total);
        telemetry.addData("current total hubs (A)", "%.2f", hubAmps);
        telemetry.addData("current not motors: servos etc. (A)", "%.2f", hubAmps - total);
        telemetry.addData("battery (V)", "%.2f", volts);
        telemetry.addData("battery lowest (V)", "%.2f", minVolts);
    }
}
