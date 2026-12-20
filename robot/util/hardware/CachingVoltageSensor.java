package org.firstinspires.ftc.teamcode.robot.util.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

/** Напряжение батареи, читается не чаще одного раза в интервал (по умолчанию 200 мс). */
public class CachingVoltageSensor {
    private final VoltageSensor sensor;
    private double voltage = 12;
    private long lastReadNanos;
    private long intervalNanos = 200_000_000L;

    public CachingVoltageSensor(HardwareMap hardwareMap, String name) {
        sensor = hardwareMap.voltageSensor.get(name);
    }

    /** Первый попавшийся датчик напряжения (у хаба он есть всегда). */
    public CachingVoltageSensor(HardwareMap hardwareMap) {
        sensor = hardwareMap.voltageSensor.iterator().next();
    }

    public double getVoltage() {
        if (System.nanoTime() - lastReadNanos > intervalNanos) {
            voltage = sensor.getVoltage();
            lastReadNanos = System.nanoTime();
        }
        return voltage;
    }

    public void setIntervalMs(long millis) {
        intervalNanos = millis * 1_000_000L;
    }
}
