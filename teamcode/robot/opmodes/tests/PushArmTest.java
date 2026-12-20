package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.subsystems.PushArm;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * Тест пушбэка (серво "pushback").
 *   △            — вверх/вниз (upDegrees / downDegrees, как в телеопе)
 *   D-pad ↑ / ↓  — ручная позиция ±step градусов (чтобы подобрать up/down)
 *   ✕            — вниз (downDegrees)
 * Подобранные градусы из телеметрии впиши в PushArm.upDegrees / downDegrees.
 */
@Configurable
@TeleOp(name = "PushArmTest", group = "!1Tests")
public class PushArmTest extends NextFTCOpMode {
    /** Шаг ручной подстройки, градусы серво. */
    public static double stepDegrees = 5;

    private final PushArm pushArm = PushArm.INSTANCE;
    private double manualDegrees = PushArm.downDegrees;
    private String mode = "down";

    public PushArmTest() {
        addComponents(new SubsystemComponent(pushArm), BindingsComponent.INSTANCE);
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        manualDegrees = PushArm.downDegrees;
        mode = "down";
        Gamepads.gamepad1().triangle().whenBecomesTrue(() -> {
            pushArm.toggle();
            manualDegrees = pushArm.isUp() ? PushArm.upDegrees : PushArm.downDegrees;
            mode = pushArm.isUp() ? "up" : "down";
        });
        Gamepads.gamepad1().cross().whenBecomesTrue(() -> {
            pushArm.moveDown();
            manualDegrees = PushArm.downDegrees;
            mode = "down";
        });
        Gamepads.gamepad1().dpadUp().whenBecomesTrue(() -> nudge(stepDegrees));
        Gamepads.gamepad1().dpadDown().whenBecomesTrue(() -> nudge(-stepDegrees));
    }

    private void nudge(double delta) {
        manualDegrees = Range.clip(manualDegrees + delta, 0, PushArm.servoRangeDegrees);
        pushArm.setPosition(manualDegrees / PushArm.servoRangeDegrees);
        mode = "manual";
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
        telemetry.addData("mode", mode);
        telemetry.addData("degrees", "%.1f", manualDegrees);
        telemetry.addData("servo position", "%.3f", manualDegrees / PushArm.servoRangeDegrees);
        telemetry.addData("upDegrees / downDegrees", "%.0f / %.0f", PushArm.upDegrees, PushArm.downDegrees);
        telemetry.addLine("△: вверх/вниз   D-pad ↑/↓: ±" + stepDegrees + "°   ✕: вниз");
        telemetry.update();
    }
}
