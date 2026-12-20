package org.firstinspires.ftc.teamcode.robot.util.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** Мотор, который не шлёт команду на хаб, если мощность почти не изменилась. */
public class CachingMotor {
    private final DcMotorEx motor;
    private double lastPower;
    private double threshold = 0.01;

    public CachingMotor(HardwareMap hardwareMap, String name) {
        motor = hardwareMap.get(DcMotorEx.class, name);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void setPower(double power) {
        if (Math.abs(power - lastPower) > threshold || (power == 0 && lastPower != 0)) {
            lastPower = power;
            motor.setPower(power);
        }
    }

    public double getPower() {
        return lastPower;
    }

    public void setThreshold(double threshold) {
        this.threshold = threshold;
    }

    public void setDirection(DcMotorSimple.Direction direction) {
        motor.setDirection(direction);
    }

    public void setZeroPowerBehavior(DcMotor.ZeroPowerBehavior behavior) {
        motor.setZeroPowerBehavior(behavior);
    }

    public DcMotorEx raw() {
        return motor;
    }
}
