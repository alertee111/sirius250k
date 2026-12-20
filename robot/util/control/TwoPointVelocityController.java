package org.firstinspires.ftc.teamcode.robot.util.control;

/**
 * Регулятор скорости, у которого kV линейно меняется между двумя опорными скоростями
 * (kV1 на speed1, kV2 на speed2). Плюс P и постоянный kS.
 */
public class TwoPointVelocityController {
    private double kP, kS, kV1, kV2;
    private final double speed1, speed2;

    public TwoPointVelocityController(double kP, double kS, double kV1, double kV2, double speed1, double speed2) {
        setCoefficients(kP, kS, kV1, kV2);
        this.speed1 = speed1;
        this.speed2 = speed2;
    }

    public void setCoefficients(double kP, double kS, double kV1, double kV2) {
        this.kP = kP;
        this.kS = kS;
        this.kV1 = kV1;
        this.kV2 = kV2;
    }

    public double calculate(double current, double target) {
        double kV = kV1 + (target - speed1) / (speed2 - speed1) * (kV2 - kV1);
        double feedforward = kV * target;
        double feedback = kP * (target - current);
        return feedforward + feedback + kS;
    }
}
