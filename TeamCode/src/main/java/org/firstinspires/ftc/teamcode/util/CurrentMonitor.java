package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Motor current draw and battery voltage, for finding what drains the battery. Each current read
 * is its own hub transaction (not part of a bulk read), so they are refreshed every
 * REFRESH_MS instead of every loop to keep the control loop fast.
 */
public class CurrentMonitor {
    private static final double REFRESH_MS = 250;

    private final Map<String, DcMotorEx> motors = new LinkedHashMap<>();
    private final Map<String, Double> amps = new LinkedHashMap<>();
    private final VoltageSensor battery;
    private final ElapsedTime sinceRefresh = new ElapsedTime();
    private double volts = 0;
    private boolean read = false;

    public CurrentMonitor(HardwareMap hardwareMap, String... motorNames) {
        for (String name : motorNames) {
            motors.put(name, hardwareMap.get(DcMotorEx.class, name));
        }
        battery = hardwareMap.voltageSensor.iterator().next();
    }

    /** Adds the readings to the given telemetry, re-reading the hardware at most every REFRESH_MS. */
    public void addTo(Telemetry telemetry) {
        if (!read || sinceRefresh.milliseconds() >= REFRESH_MS) {
            for (Map.Entry<String, DcMotorEx> motor : motors.entrySet()) {
                amps.put(motor.getKey(), motor.getValue().getCurrent(CurrentUnit.AMPS));
            }
            volts = battery.getVoltage();
            sinceRefresh.reset();
            read = true;
        }
        double total = 0;
        for (Map.Entry<String, Double> entry : amps.entrySet()) {
            telemetry.addData("current " + entry.getKey() + " (A)", "%.2f", entry.getValue());
            total += entry.getValue();
        }
        telemetry.addData("current total motors (A)", "%.2f", total);
        telemetry.addData("battery (V)", "%.2f", volts);
    }
}
