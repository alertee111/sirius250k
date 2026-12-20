package org.firstinspires.ftc.teamcode.robot.util.control;

import org.firstinspires.ftc.teamcode.robot.util.math.LowPassFilter;

/**
 * Разгон на полной мощности, пока ошибка большая (с гистерезисом), затем удержание через PSV + I.
 *
 * I убирает постоянную ошибку (feedforward чуть не совпадает с реальностью). Защита от накопления:
 * копится только в режиме HOLD и только при |ошибке| < iZone (во время просадки от мяча не копится),
 * вклад I ограничен ±iMax мощности.
 */
public class BangBangPsvController {
    public enum State { SPIN_UP, HOLD }

    private final PsvController psv = new PsvController(0, 0, 0);
    private final LowPassFilter filter = new LowPassFilter(1);
    private double threshold, hysteresisK;
    private double kI = 0, iZone = 0, iMax = 0;
    private double integral = 0;
    private long lastNanos = 0;
    private State state = State.SPIN_UP;

    public BangBangPsvController(double kP, double kS, double kV, double threshold, double hysteresisK, double alpha) {
        setCoefficients(kP, kS, kV, threshold, hysteresisK, alpha);
    }

    public void setCoefficients(double kP, double kS, double kV, double threshold, double hysteresisK, double alpha) {
        psv.setCoefficients(kP, kS, kV);
        filter.setAlpha(alpha);
        this.threshold = threshold;
        this.hysteresisK = hysteresisK;
    }

    /** Интегральная часть: kI — мощность на (тик/с · с), iZone — копить только при |ошибке| меньше, iMax — предел вклада. */
    public void setIntegral(double kI, double iZone, double iMax) {
        this.kI = kI;
        this.iZone = iZone;
        this.iMax = iMax;
    }

    public State getState() {
        return state;
    }

    /** Вклад I в мощность (до компенсации напряжения). */
    public double getIntegralPower() {
        return kI * integral;
    }

    /** Сбросить накопленное (при старте OpMode). */
    public void reset() {
        integral = 0;
        lastNanos = 0;
        state = State.SPIN_UP;
    }

    public double calculate(double current, double target, double voltage) {
        long now = System.nanoTime();
        double dt = lastNanos == 0 ? 0 : Math.min((now - lastNanos) / 1e9, 0.1);
        lastNanos = now;

        double velocity = filter.calculate(current);
        double error = target - velocity;

        if (target == 0) {
            integral = 0;
            state = State.SPIN_UP;
            return 0.0;
        }

        double switchThreshold = state == State.SPIN_UP ? threshold * hysteresisK : threshold;
        state = error > switchThreshold ? State.SPIN_UP : State.HOLD;

        if (state == State.SPIN_UP) return 1.0;   // I не копим и не сбрасываем — он про постоянную ошибку

        if (kI > 0) {
            if (Math.abs(error) < iZone) integral += error * dt;
            double limit = iMax / kI;
            integral = Math.max(-limit, Math.min(limit, integral));
        } else {
            integral = 0;
        }

        double output = psv.calculate(velocity, target, voltage) + kI * integral * 12.0 / voltage;
        return Math.max(-1.0, Math.min(1.0, output));
    }
}
