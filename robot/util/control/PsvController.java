package org.firstinspires.ftc.teamcode.robot.util.control;

/** Регулятор скорости: P + статическое трение (kS) + feedforward по скорости (kV), с компенсацией напряжения. */
public class PsvController {
    private double kP, kS, kV;

    public PsvController(double kP, double kS, double kV) {
        setCoefficients(kP, kS, kV);
    }

    public void setCoefficients(double kP, double kS, double kV) {
        this.kP = kP;
        this.kS = kS;
        this.kV = kV;
    }

    public double calculate(double current, double target, double voltage) {
        double output = kV * target
                + kP * (target - current)
                + (target != 0.0 ? Math.signum(target) * kS : 0.0);
        return output * 12.0 / voltage;
    }
}
