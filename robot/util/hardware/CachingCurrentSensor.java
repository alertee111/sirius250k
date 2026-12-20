package org.firstinspires.ftc.teamcode.robot.util.hardware;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/** Ток мотора, читается не чаще одного раза в интервал (по умолчанию 50 мс). */
public class CachingCurrentSensor {
    private final DcMotorEx motor;
    private double current;
    private long lastReadNanos;
    private long intervalNanos = 50_000_000L;

    public CachingCurrentSensor(HardwareMap hardwareMap, String motorName) {
        motor = hardwareMap.get(DcMotorEx.class, motorName);
    }

    public double getCurrentAmps() {
        if (System.nanoTime() - lastReadNanos > intervalNanos) {
            current = motor.getCurrent(CurrentUnit.AMPS);
            lastReadNanos = System.nanoTime();
        }
        return current;
    }

    public void setIntervalMs(long millis) {
        intervalNanos = millis * 1_000_000L;
    }
}
