package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.subsystems.Gate;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;

import java.util.Locale;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.GamepadEx;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * Тест интейка: направления и мощности интейка и транспортёра по отдельности.
 *   ✕ (держать) — только интейк       ○ (держать) — только транспортёр
 *   △ (держать) — оба (как в телеопе)  □ (держать) — оба назад (выплюнуть)
 *   D-pad ↑/↓   — мощность ±0.1
 *   R1          — гейт открыть/закрыть (шутер выключен — мяч упрётся в маховик, осторожно)
 * Что проверить: при + мощности мяч едет ВНУТРЬ и интейком, и транспортёром.
 * Если какой-то едет наружу — поменять его setDirection в Intake.initialize().
 */
@Configurable
@TeleOp(name = "IntakeTest", group = "!1Tests")
public class IntakeTest extends NextFTCOpMode {
    public static double step = 0.1;

    private final Intake intake = Intake.INSTANCE;
    private final Gate gate = Gate.INSTANCE;
    private GamepadEx pad;
    private double power = 1.0;
    private boolean gateOpen = false;

    public IntakeTest() {
        addComponents(new SubsystemComponent(intake, gate), BindingsComponent.INSTANCE);
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        pad = Gamepads.gamepad1();
        power = 1.0;
        gateOpen = false;
        // Читаются через get() — создаём заранее
        pad.cross();
        pad.circle();
        pad.triangle();
        pad.square();
    }

    @Override
    public void onStartButtonPressed() {
        pad.dpadUp().whenBecomesTrue(() -> power = Range.clip(power + step, 0, 1));
        pad.dpadDown().whenBecomesTrue(() -> power = Range.clip(power - step, 0, 1));
        pad.rightBumper().whenBecomesTrue(() -> gateOpen = !gateOpen);
    }

    @Override
    public void onUpdate() {
        String mode;
        if (pad.cross().get()) {
            intake.setPowers(power, 0);
            mode = "только интейк";
        } else if (pad.circle().get()) {
            intake.setPowers(0, power);
            mode = "только транспортёр";
        } else if (pad.triangle().get()) {
            intake.setPower(power);
            mode = "оба внутрь";
        } else if (pad.square().get()) {
            intake.setPower(-power);
            mode = "оба наружу";
        } else {
            intake.stop();
            mode = "стоп";
        }
        gate.setOpen(gateOpen);

        telemetry.addData("режим", mode);
        telemetry.addData("мощность", String.format(Locale.US, "%.1f", power));
        telemetry.addData("гейт", gateOpen ? "ОТКРЫТ" : "закрыт");
        telemetry.addLine("✕ интейк  ○ транспортёр  △ оба  □ назад  ↑↓ мощность  R1 гейт");
        telemetry.addLine("При + мощности мяч должен ехать ВНУТРЬ. Нет — поменяй направление в Intake.");
        telemetry.update();
    }
}
