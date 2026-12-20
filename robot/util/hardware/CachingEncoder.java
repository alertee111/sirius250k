package org.firstinspires.ftc.teamcode.robot.util.hardware;

import com.qualcomm.robotcore.hardware.DcMotorEx;

/** Энкодер, который читается с хаба максимум один раз за цикл (вызывай update() в начале цикла). */
public class CachingEncoder {
    private final DcMotorEx motor;
    private boolean positionFresh;
    private boolean velocityFresh;
    private int position;
    private double velocity;
    private int offset;
    private int sign = 1;

    public CachingEncoder(DcMotorEx motor) {
        this.motor = motor;
    }

    public void update() {
        positionFresh = false;
        velocityFresh = false;
    }

    public int getPosition() {
        if (!positionFresh) {
            position = motor.getCurrentPosition();
            positionFresh = true;
        }
        return sign * (position - offset);
    }

    public double getVelocity() {
        if (!velocityFresh) {
            velocity = motor.getVelocity();
            velocityFresh = true;
        }
        return sign * velocity;
    }

    public void reset() {
        offset = motor.getCurrentPosition();
        position = offset;
        positionFresh = true;
    }

    public void setReversed(boolean reversed) {
        sign = reversed ? -1 : 1;
    }
}
