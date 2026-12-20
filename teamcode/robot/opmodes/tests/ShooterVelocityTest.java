package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.robot.opmodes.teleop.AdilTeleOp;
import org.firstinspires.ftc.teamcode.robot.subsystems.Gate;
import org.firstinspires.ftc.teamcode.robot.util.control.FeedReadiness;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.GamepadEx;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Тест шутера с ручной скоростью — тем же регулятором, что в телеопе (swP/swS/swV из Shooter).
 *   ✕            — шутер вкл/выкл
 *   D-pad ↑ / ↓  — скорость ±smallStep
 *   D-pad → / ←  — скорость ±bigStep
 *   R1 (держать) — стрелять: гейт открыт + подача (как в телеопе)
 *   L1 (держать) — только интейк (набрать мячи)
 * Скорость в тиках/с (как в таблице Shooter) и в RPM мотора.
 * Графики скорость/цель/мощность — в Panels (http://192.168.43.1:8001).
 */
@Configurable
@TeleOp(name = "ShooterVelocityTest", group = "!1Tests")
public class ShooterVelocityTest extends NextFTCOpMode {
    public static double startVelocity = 1250;
    public static double smallStep = 10;
    public static double bigStep = 50;
    /** Тиков энкодера на оборот вала мотора (голый goBILDA / REV HD = 28). Только для показа RPM. */
    public static double ticksPerRev = 28;
    public static double feedPower = 1.0;
    /** Пауза после открытия гейта до подачи, мс (как feedDelayMs в телеопе). */
    public static double feedDelayMs = 350;

    private final Shooter shooter = Shooter.INSTANCE;
    private final Gate gate = Gate.INSTANCE;
    private final Intake intake = Intake.INSTANCE;
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private final ElapsedTime shootTimer = new ElapsedTime();
    private final ElapsedTime recoverTimer = new ElapsedTime();

    private final FeedReadiness feedReadiness = new FeedReadiness();
    private GamepadEx pad;
    private double target;
    private boolean enabled = false, wasShooting = false, wasAtTarget = false;
    private double minDuringShot = 0, lastRecoverMs = 0;

    public ShooterVelocityTest() {
        addComponents(
                new SubsystemComponent(shooter, gate, intake),
                BindingsComponent.INSTANCE,
                BulkReadComponent.INSTANCE
        );
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        pad = Gamepads.gamepad1();
        target = startVelocity;
        enabled = false;
        // Создаём заранее: читаются через get() в onUpdate
        pad.rightBumper();
        pad.leftBumper();
    }

    @Override
    public void onStartButtonPressed() {
        pad.cross().whenBecomesTrue(() -> enabled = !enabled);
        pad.dpadUp().whenBecomesTrue(() -> target += smallStep);
        pad.dpadDown().whenBecomesTrue(() -> target = Math.max(0, target - smallStep));
        pad.dpadRight().whenBecomesTrue(() -> target += bigStep);
        pad.dpadLeft().whenBecomesTrue(() -> target = Math.max(0, target - bigStep));
    }

    @Override
    public void onWaitForStart() {
        telemetry.addLine("Start, потом ✕ — включить шутер");
        telemetry.update();
    }

    @Override
    public void onUpdate() {
        if (enabled) shooter.setTargetVelocity(target);
        else shooter.stop();

        boolean shooting = enabled && pad.rightBumper().get();
        gate.setOpen(shooting);
        if (shooting && !wasShooting) {
            shootTimer.reset();
            minDuringShot = shooter.getVelocity();
        }
        wasShooting = shooting;

        // Та же логика подачи, что в телеопе (AdilTeleOp.feedTolerance / feedStableMs)
        boolean feedReady = feedReadiness.update(shooter.getTargetVelocity(), shooter.getVelocity(),
                AdilTeleOp.feedTolerance, AdilTeleOp.feedStableMs);

        if (shooting) {
            minDuringShot = Math.min(minDuringShot, shooter.getVelocity());
            if (shootTimer.milliseconds() >= feedDelayMs && (!AdilTeleOp.feedOnlyAtSpeed || feedReady))
                intake.setPower(feedPower);   // подряд, как в телеопе
            else intake.stop();
        } else if (pad.leftBumper().get()) {
            intake.setPower(feedPower);
        } else {
            intake.stop();
        }

        // Время восстановления скорости после просадки (мяч вылетел)
        boolean atTarget = enabled && shooter.atTarget();
        if (wasAtTarget && !atTarget) recoverTimer.reset();
        if (!wasAtTarget && atTarget && enabled) lastRecoverMs = recoverTimer.milliseconds();
        wasAtTarget = atTarget;

        double velocity = shooter.getVelocity();
        data("shooter", enabled ? "ВКЛ" : "выкл");
        data("target t/s", target);
        data("velocity t/s", velocity);
        data("error t/s", target - velocity);
        data("target RPM", target * 60 / ticksPerRev);
        data("velocity RPM", velocity * 60 / ticksPerRev);
        data("power", shooter.getPower());
        data("I power", shooter.getIntegralPower());
        data("at target", shooter.atTarget());
        data("feed ready", feedReady);
        data("min during shot", minDuringShot);
        data("last recover ms", lastRecoverMs);
        telemetry.addLine("✕ вкл/выкл  ↑↓ ±" + smallStep + "  →← ±" + bigStep + "  R1 стрелять  L1 интейк");
        // Числа для графиков Panels (уйдут тем же telemetry.update())
        panels.addData("graph target", target);
        panels.addData("graph velocity", velocity);
        panels.addData("graph power x1000", shooter.getPower() * 1000);
        telemetry.update();
    }

    private void data(String key, Object value) {
        telemetry.addData(key, value);
    }
}
