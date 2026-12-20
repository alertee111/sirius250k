package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.opmodes.teleop.AdilTeleOp;
import org.firstinspires.ftc.teamcode.robot.subsystems.Gate;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import java.util.Locale;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.GamepadEx;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * РУЧНАЯ НАСТРОЙКА PID ШУТЕРА ЧЕРЕЗ PANELS (http://192.168.43.1:8001).
 *
 * Коэффициенты — Panels → Configurables → Shooter: swP, swI, swS, swV, swIZone, swIMax, bangBangThreshold.
 * Меняешь — сразу работает (регулятор перечитывает их каждый цикл), перезапуск не нужен.
 * Скорость и ступеньки — Panels → Configurables → ShooterPidTuner.
 *
 * Графики — Panels → Graph: target, velocity, error, power×1000.
 *
 * Кнопки:
 *   ✕            — шутер вкл/выкл
 *   △            — ступеньки вкл/выкл: цель сама прыгает lowVelocity ↔ highVelocity каждые stepPeriodMs
 *   D-pad ↑ / ↓  — targetVelocity ±10,  → / ← ±50
 *   R1 (держать) — стрелять подряд (проверка просадки), L1 — интейк
 *
 * ПОРЯДОК:
 *  1) swP = 0, swI = 0. Ступеньки выкл. Ставь разные targetVelocity (1300, 1500, 1700):
 *     подбирай swV, чтобы velocity сама почти доходила до target (ошибка меньше ~20). swS — если на малых не доходит.
 *  2) Включи ступеньки (△). Поднимай swP, пока velocity не начнёт перелетать target / дрожать, потом ×0.7.
 *  3) Если остаётся постоянная ошибка — swI понемногу (0.0005 → 0.001 → 0.002).
 *  4) R1 очередью: смотри «просадка» и «восстановление» — чем меньше, тем стабильнее очередь.
 *  Подобрал — пришли числа, впишу в Shooter.
 */
@Configurable
@TeleOp(name = "ShooterPidTuner", group = "!1Tests")
public class ShooterPidTuner extends NextFTCOpMode {
    /** Цель, когда ступеньки выключены, тики/с. */
    public static double targetVelocity = 1500;
    /** Ступеньки: цель прыгает между этими значениями. */
    public static double lowVelocity = 1350, highVelocity = 1650;
    public static double stepPeriodMs = 2000;
    public static double smallStep = 10, bigStep = 50;

    private final Shooter shooter = Shooter.INSTANCE;
    private final Gate gate = Gate.INSTANCE;
    private final Intake intake = Intake.INSTANCE;
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private final ElapsedTime stepTimer = new ElapsedTime();
    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime recoverTimer = new ElapsedTime();

    private GamepadEx pad;
    private boolean enabled = false, stepping = false, stepHigh = false, wasShooting = false;
    private double target = 0;
    // Оценка ступеньки
    private double stepStartMs = 0, settleMs = 0, overshoot = 0;
    private boolean settled = false;
    // Очередь
    private double minDuringShot = 0, lastRecoverMs = 0;
    private boolean recovering = false;

    public ShooterPidTuner() {
        addComponents(new SubsystemComponent(shooter, gate, intake), BindingsComponent.INSTANCE, BulkReadComponent.INSTANCE);
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        pad = Gamepads.gamepad1();
        enabled = false;
        stepping = false;
        pad.rightBumper();
        pad.leftBumper();
    }

    @Override
    public void onWaitForStart() {
        telemetry.addLine("Start → ✕ шутер, △ ступеньки. Коэффициенты — Panels → Shooter");
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        pad.cross().whenBecomesTrue(() -> enabled = !enabled);
        pad.triangle().whenBecomesTrue(() -> {
            stepping = !stepping;
            stepTimer.reset();
            stepHigh = false;
            newStep();
        });
        pad.dpadUp().whenBecomesTrue(() -> targetVelocity += smallStep);
        pad.dpadDown().whenBecomesTrue(() -> targetVelocity = Math.max(0, targetVelocity - smallStep));
        pad.dpadRight().whenBecomesTrue(() -> targetVelocity += bigStep);
        pad.dpadLeft().whenBecomesTrue(() -> targetVelocity = Math.max(0, targetVelocity - bigStep));
    }

    private void newStep() {
        stepStartMs = stepTimer.milliseconds();
        settled = false;
        settleMs = 0;
        overshoot = 0;
    }

    @Override
    public void onUpdate() {
        // Цель
        if (stepping && stepTimer.milliseconds() - stepStartMs >= stepPeriodMs) {
            stepHigh = !stepHigh;
            newStep();
        }
        double newTarget = stepping ? (stepHigh ? highVelocity : lowVelocity) : targetVelocity;
        if (newTarget != target && !stepping) newStep();
        target = newTarget;

        if (enabled) shooter.setTargetVelocity(target);
        else shooter.stop();

        double velocity = shooter.getVelocity();
        double error = target - velocity;

        // Ступенька: перерегулирование (в сторону за целью) и время выхода в ±20
        if (enabled) {
            boolean goingUp = !stepping || stepHigh;
            double over = goingUp ? velocity - target : target - velocity;
            overshoot = Math.max(overshoot, over);
            if (!settled && Math.abs(error) < 20) {
                settled = true;
                settleMs = stepTimer.milliseconds() - stepStartMs;
            }
        }

        // Стрельба подряд
        boolean shooting = enabled && pad.rightBumper().get();
        gate.setOpen(shooting);
        if (shooting && !wasShooting) {
            shootTimer.reset();
            minDuringShot = velocity;
        }
        wasShooting = shooting;
        if (shooting) {
            minDuringShot = Math.min(minDuringShot, velocity);
            if (shootTimer.milliseconds() >= AdilTeleOp.feedDelayMs) intake.setPower(AdilTeleOp.shootFeedPower);
            else intake.stop();
        } else if (pad.leftBumper().get()) intake.setPower(AdilTeleOp.intakePower);
        else intake.stop();

        // Восстановление после просадки (мяч вылетел → снова в ±20)
        if (enabled && error > 60 && !recovering) {
            recovering = true;
            recoverTimer.reset();
        }
        if (recovering && Math.abs(error) < 20) {
            recovering = false;
            lastRecoverMs = recoverTimer.milliseconds();
        }

        telemetry.addLine(String.format(Locale.US, "ЦЕЛЬ %.0f   СКОРОСТЬ %.0f   ОШИБКА %+.0f",
                target, velocity, error));
        telemetry.addLine(String.format(Locale.US, "шутер %s   ступеньки %s",
                enabled ? "ВКЛ" : "выкл (✕)", stepping ? "ВКЛ" : "выкл (△)"));
        telemetry.addLine(String.format(Locale.US, "swP %.4f  swI %.4f  swS %.4f  swV %.6f",
                Shooter.swP, Shooter.swI, Shooter.swS, Shooter.swV));
        telemetry.addLine(String.format(Locale.US, "bangBang %.0f  iZone %.0f  iMax %.3f",
                Shooter.bangBangThreshold, Shooter.swIZone, Shooter.swIMax));
        telemetry.addLine(String.format(Locale.US, "СТУПЕНЬКА: выход ±20 за %s   перерегулирование %.0f",
                settled ? String.format(Locale.US, "%.0f мс", settleMs) : "—", overshoot));
        telemetry.addLine(String.format(Locale.US, "ОЧЕРЕДЬ: просадка до %.0f (%.0f)   восстановление %.0f мс",
                minDuringShot, minDuringShot - target, lastRecoverMs));
        telemetry.addLine(String.format(Locale.US, "power %.3f   I %.4f   %.1f В",
                shooter.getPower(), shooter.getIntegralPower(), shooter.getVoltage()));
        telemetry.addLine("✕ шутер  △ ступеньки  ↑↓ ±" + smallStep + "  →← ±" + bigStep + "  R1 очередь  L1 интейк");

        panels.addData("target", target);
        panels.addData("velocity", velocity);
        panels.addData("error", error);
        panels.addData("power x1000", shooter.getPower() * 1000);
        telemetry.update();
    }
}
