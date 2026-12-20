package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.subsystems.Gate;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * Тест сервы stopper (гейт) на NextFTC.
 * При старте ставит её в 0, дальше:
 *   D-pad ↑ / ↓  — позиция +step / −step
 *   ✕            — обратно в 0
 * Текущая позиция видна в телеметрии — её можно вписать в Gate как открытую/закрытую.
 */
@Configurable
@TeleOp(name = "StopperTest", group = "!1Tests")
public class StopperTest extends NextFTCOpMode {
    /** Шаг изменения позиции за одно нажатие (0.05 = 5% хода сервы). */
    public static double step = 0.05;

    private double position = 0;

    public StopperTest() {
        addComponents(new SubsystemComponent(Gate.INSTANCE), BindingsComponent.INSTANCE);
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        position = 0;
        Gate.INSTANCE.setPosition(position);
        Gamepads.gamepad1().dpadUp().whenBecomesTrue(() -> move(step));
        Gamepads.gamepad1().dpadDown().whenBecomesTrue(() -> move(-step));
        Gamepads.gamepad1().a().whenBecomesTrue(() -> move(-position));
    }

    private void move(double delta) {
        position = Range.clip(position + delta, 0, 1);
        Gate.INSTANCE.setPosition(position);
    }

    @Override
    public void onWaitForStart() {
        show();
    }

    @Override
    public void onUpdate() {
        show();
    }

    private void show() {
        telemetry.addData("stopper position", "%.3f", position);
        telemetry.addLine("D-pad ↑/↓: ±" + step + "   ✕: в 0");
        telemetry.update();
    }
}
