package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.util.hardware.CachingVoltageSensor;

import java.util.ArrayList;
import java.util.List;

/**
 * Автоподбор регулятора шутера (swS, swV, swP из Shooter).
 * Регулятор шутера: power = (swS + swV·target + swP·(target − v)) · 12 / V.
 *
 * Шаг 1 — feedforward: крутит маховик на нескольких фиксированных мощностях, меряет установившуюся скорость
 *          и линейной регрессией находит swS (трение) и swV (мощность на 1 тик/с).
 * Шаг 2 — swP: для каждого кандидата делает ступеньку (target − stepSize → target) и смотрит
 *          перерегулирование, время выхода и дрожание. Берёт самый быстрый без перерегулирования и раскачки.
 *
 * Перед запуском: БЕЗ МЯЧЕЙ, маховик свободен, батарея заряжена. Идёт ~40 с.
 * Результат пишется в телеметрию и сразу применяется к Shooter (до перезапуска приложения) —
 * перепиши значения в Shooter.java.
 */
@Configurable
@TeleOp(name = "ShooterAutoTune", group = "!1Tests")
public class ShooterAutoTune extends LinearOpMode {
    // --- Шаг 1: feedforward ---
    public static double[] ffPowers = {0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9};
    /** Сколько ждать на каждой мощности, пока скорость установится, мс. */
    public static double ffSettleMs = 1800;
    /** Сколько усреднять после этого, мс. */
    public static double ffMeasureMs = 700;

    // --- Шаг 2: swP ---
    /** Скорость, на которой проверяем (рабочая скорость шутера), тики/с. */
    public static double testVelocity = 1250;
    /** Размер ступеньки: стартуем с testVelocity − stepSize, тики/с. */
    public static double stepSize = 200;
    public static double[] kpCandidates = {0.001, 0.002, 0.003, 0.005, 0.008, 0.012};
    /** Длительность ступеньки, мс (последняя секунда — оценка дрожания). */
    public static double stepMs = 2500;
    /** Допустимое перерегулирование, тики/с. */
    public static double maxOvershoot = 40;
    /** Допустимое дрожание (СКО скорости на установившемся участке), тики/с. */
    public static double maxJitter = 20;

    private DcMotorEx motor1, motor2;
    private CachingVoltageSensor voltageSensor;
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    private String phase = "";
    private final List<String> log = new ArrayList<>();

    /** Расчёт мощности по текущей скорости, напряжению и времени шага. */
    private interface PowerLaw {
        double power(double velocity, double voltage, double tMs);
    }

    /** Статистика одного прогона. */
    private static class Run {
        double sum, sumSq, voltSum;
        int n;
        double maxVelocity = -1e9;
        double firstInTolMs = -1, lastOutTolMs = 0;

        double mean() { return n > 0 ? sum / n : 0; }
        double std() { return n > 1 ? Math.sqrt(Math.max(0, sumSq / n - mean() * mean())) : 0; }
        double meanVoltage() { return n > 0 ? voltSum / n : 12; }
    }

    @Override
    public void runOpMode() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        motor1 = hardwareMap.get(DcMotorEx.class, HardwareNames.SHOOTER_MOTOR_1);
        motor2 = hardwareMap.get(DcMotorEx.class, HardwareNames.SHOOTER_MOTOR_2);
        motor1.setDirection(DcMotorSimple.Direction.FORWARD);   // как в Shooter
        motor2.setDirection(DcMotorSimple.Direction.REVERSE);
        for (DcMotorEx m : new DcMotorEx[]{motor1, motor2}) {
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        voltageSensor = new CachingVoltageSensor(hardwareMap);
        voltageSensor.setIntervalMs(50);

        telemetry.addLine("ShooterAutoTune: БЕЗ МЯЧЕЙ, маховик свободен.");
        telemetry.addLine("Start — начать (~40 с). Stop — прервать в любой момент.");
        telemetry.update();
        waitForStart();

        try {
            // ===== Шаг 1: feedforward =====
            int k = ffPowers.length;
            double[] xs = new double[k], ys = new double[k];
            for (int i = 0; i < k && opModeIsActive(); i++) {
                final double p = ffPowers[i];
                phase = String.format("FF %d/%d: power %.2f", i + 1, k, p);
                run(ffSettleMs, (v, volt, t) -> p, 0, false);
                Run r = run(ffMeasureMs, (v, volt, t) -> p, 0, false);
                xs[i] = r.mean();
                ys[i] = p * r.meanVoltage() / 12.0;   // мощность, приведённая к 12 В
                log.add(String.format("power %.2f → %.0f t/s (%.2f V)", p, xs[i], r.meanVoltage()));
            }
            if (!opModeIsActive()) return;

            double[] fit = linearFit(xs, ys);   // ys = kS + kV·xs
            final double kS = Math.max(0, fit[0]);
            final double kV = fit[1];
            double r2 = fit[2];
            log.add(String.format("FF: swS=%.4f swV=%.6f (R²=%.4f)", kS, kV, r2));
            if (kV <= 0) {
                fail("swV ≤ 0 — скорость не растёт с мощностью. Проверь моторы/энкодеры/направления.");
                return;
            }

            // ===== Шаг 2: swP =====
            double bestKp = Double.NaN, bestSettle = Double.MAX_VALUE;
            double fallbackKp = kpCandidates[0], fallbackJitter = Double.MAX_VALUE;
            for (int i = 0; i < kpCandidates.length && opModeIsActive(); i++) {
                final double kP = kpCandidates[i];
                final double start = testVelocity - stepSize;

                // Встать на стартовую скорость только feedforward'ом
                phase = String.format("kP %d/%d (%.4f): подготовка", i + 1, kpCandidates.length, kP);
                run(2000, (v, volt, t) -> (kS + kV * start) * 12.0 / volt, start, false);

                // Ступенька до testVelocity с P (без bang-bang — меряем именно P)
                phase = String.format("kP %d/%d (%.4f): ступенька", i + 1, kpCandidates.length, kP);
                Run step = run(stepMs, (v, volt, t) ->
                        (kS + kV * testVelocity + kP * (testVelocity - v)) * 12.0 / volt, testVelocity, true);
                if (!opModeIsActive()) return;

                double overshoot = step.maxVelocity - testVelocity;
                double jitter = step.std();
                double steadyErr = testVelocity - step.mean();
                boolean settled = step.lastOutTolMs < stepMs - 1000;
                boolean ok = overshoot <= maxOvershoot && jitter <= maxJitter && settled;
                log.add(String.format("kP %.4f: выход %.0f мс, перерег %.0f, дрожь %.1f, ошибка %.0f %s",
                        kP, step.lastOutTolMs, overshoot, jitter, steadyErr, ok ? "OK" : "✗"));

                if (ok && step.lastOutTolMs < bestSettle) {
                    bestSettle = step.lastOutTolMs;
                    bestKp = kP;
                }
                if (jitter < fallbackJitter) {
                    fallbackJitter = jitter;
                    fallbackKp = kP;
                }
            }
            if (!opModeIsActive()) return;
            stopMotors();

            boolean found = !Double.isNaN(bestKp);
            double kP = found ? bestKp : fallbackKp;

            // Применить сразу (живёт до перезапуска приложения)
            Shooter.swS = kS;
            Shooter.swV = kV;
            Shooter.swP = kP;

            phase = "ГОТОВО";
            while (opModeIsActive()) {
                telemetry.addLine("===== РЕЗУЛЬТАТ (впиши в Shooter.java) =====");
                telemetry.addData("swS", "%.4f", kS);
                telemetry.addData("swV", "%.6f", kV);
                telemetry.addData("swP", "%.4f%s", kP, found ? "" : "  (ни один не прошёл — взят самый спокойный)");
                telemetry.addData("R² feedforward", "%.4f%s", r2, r2 < 0.98 ? "  (низкий — проверь батарею/механику)" : "");
                telemetry.addLine("Уже применено к Shooter до перезапуска приложения.");
                showLog();
                telemetry.update();
                sleep(200);
            }
        } finally {
            stopMotors();
        }
    }

    /**
     * Крутит моторы durationMs по закону law и собирает статистику.
     * Если tailOnly — среднее/СКО считаются только по последней секунде.
     */
    private Run run(double durationMs, PowerLaw law, double target, boolean tailOnly) {
        Run r = new Run();
        ElapsedTime timer = new ElapsedTime();
        double tolerance = Shooter.atTargetTolerance;
        while (opModeIsActive() && timer.milliseconds() < durationMs) {
            double t = timer.milliseconds();
            double v = (motor1.getVelocity() + motor2.getVelocity()) / 2.0;
            double volt = voltageSensor.getVoltage();
            double power = Range.clip(law.power(v, volt, t), 0, 1);
            motor1.setPower(power);
            motor2.setPower(power);

            if (target > 0) {
                r.maxVelocity = Math.max(r.maxVelocity, v);
                if (Math.abs(target - v) <= tolerance) {
                    if (r.firstInTolMs < 0) r.firstInTolMs = t;
                } else {
                    r.lastOutTolMs = t;
                }
            }
            if (!tailOnly || t > durationMs - 1000) {
                r.sum += v;
                r.sumSq += v * v;
                r.voltSum += volt;
                r.n++;
            }

            panels.addData("velocity", v);
            panels.addData("target", target);
            panels.addData("power", power);

            telemetry.addData("фаза", phase);
            telemetry.addData("скорость", "%.0f t/s", v);
            telemetry.addData("цель", "%.0f", target);
            telemetry.addData("мощность", "%.3f", power);
            telemetry.addData("батарея", "%.2f V", volt);
            showLog();
            telemetry.update();
        }
        return r;
    }

    /** Линейная регрессия y = a + b·x. Возвращает {a, b, R²}. */
    private static double[] linearFit(double[] x, double[] y) {
        int n = x.length;
        double mx = 0, my = 0;
        for (int i = 0; i < n; i++) {
            mx += x[i];
            my += y[i];
        }
        mx /= n;
        my /= n;
        double sxy = 0, sxx = 0, syy = 0;
        for (int i = 0; i < n; i++) {
            sxy += (x[i] - mx) * (y[i] - my);
            sxx += (x[i] - mx) * (x[i] - mx);
            syy += (y[i] - my) * (y[i] - my);
        }
        double b = sxx > 0 ? sxy / sxx : 0;
        double a = my - b * mx;
        double r2 = (sxx > 0 && syy > 0) ? (sxy * sxy) / (sxx * syy) : 0;
        return new double[]{a, b, r2};
    }

    private void showLog() {
        for (String line : log) telemetry.addLine(line);
    }

    private void fail(String message) {
        stopMotors();
        while (opModeIsActive()) {
            telemetry.addLine("ОШИБКА: " + message);
            showLog();
            telemetry.update();
            sleep(200);
        }
    }

    private void stopMotors() {
        motor1.setPower(0);
        motor2.setPower(0);
    }
}
