package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * Тест турели: после Start турель встаёт прямо вперёд (угол 0°) и держит.
 * Если «вперёд» получается криво — подстрой центр:
 *   D-pad ← / →  — centerServoPosition −step / +step (меняется сразу в Turret)
 *   ✕            — снова в 0°
 * Итоговый centerServoPosition из телеметрии впиши в Turret.java.
 */
@Configurable
@TeleOp(name = "TurretForwardTest", group = "!1Tests")
public class TurretForwardTest extends NextFTCOpMode {
    /** Шаг подстройки центра за одно нажатие. */
    public static double step = 0.002;

    private final Turret turret = Turret.INSTANCE;

    public TurretForwardTest() {
        addComponents(new SubsystemComponent(turret), BindingsComponent.INSTANCE);
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        Gamepads.gamepad1().dpadLeft().whenBecomesTrue(() -> nudge(-step));
        Gamepads.gamepad1().dpadRight().whenBecomesTrue(() -> nudge(step));
        Gamepads.gamepad1().a().whenBecomesTrue(() -> turret.setTargetAngle(0));
    }

    private void nudge(double delta) {
        Turret.centerServoPosition = Range.clip(Turret.centerServoPosition + delta, 0, 1);
    }

    @Override
    public void onStartButtonPressed() {
        turret.setTargetAngle(0);
        turret.setFrozen(false);   // после initialize() турель заморожена
    }

    @Override
    public void onWaitForStart() {
        telemetry.addLine("Нажми Start — турель встанет вперёд (0°)");
        telemetry.update();
    }

    @Override
    public void onUpdate() {
        telemetry.addData("centerServoPosition", "%.4f", Turret.centerServoPosition);
        telemetry.addLine("D-pad ←/→: центр ±" + step + "   ✕: в 0°");
        turret.addTelemetry(telemetry);
        telemetry.update();
    }
}
