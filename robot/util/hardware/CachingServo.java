package org.firstinspires.ftc.teamcode.robot.util.hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

/** Серво, которое не шлёт команду на хаб, если позиция почти не изменилась. */
public class CachingServo {
    private final ServoImplEx servo;
    private double lastPosition = -1;
    private double threshold = 0.002;

    public CachingServo(HardwareMap hardwareMap, String name) {
        servo = hardwareMap.get(ServoImplEx.class, name);
    }

    public void setPosition(double position) {
        if (Math.abs(position - lastPosition) > threshold) {
            lastPosition = position;
            servo.setPosition(position);
        }
    }

    public double getPosition() {
        return lastPosition;
    }

    public void setPwmRange(double minMicros, double maxMicros) {
        servo.setPwmRange(new PwmControl.PwmRange(minMicros, maxMicros));
        lastPosition = -1;
    }

    public void disable() {
        servo.setPwmDisable();
    }

    public void enable() {
        servo.setPwmEnable();
        lastPosition = -1;
    }

    public void setThreshold(double threshold) {
        this.threshold = threshold;
    }

    public void setDirection(Servo.Direction direction) {
        servo.setDirection(direction);
    }

    public ServoImplEx raw() {
        return servo;
    }
}
