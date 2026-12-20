package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import java.util.Locale;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.ftc.GamepadEx;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * Полная калибровка турели (все параметры в Turret). Делать по порядку:
 *
 * 1. ЦЕНТР:  △ → 0°. Турель должна смотреть ровно вперёд. Нет — L1/R1 двигают centerServoPosition.
 * 2. НАПРАВЛЕНИЕ: □ → +90°. Турель должна повернуться ВЛЕВО (против часовой, если смотреть сверху).
 *    Повернулась вправо — Share переключает inverted.
 * 3. МАСШТАБ: □ (+90°) и ○ (−90°). Турель должна встать ровно поперёк робота.
 *    Не доворачивает — D-pad ↓ (меньше servoRangeDegrees), перекручивает — D-pad ↑.
 *    Потом проверь на 0° — центр мог чуть уехать, подправь L1/R1.
 * 4. ПРЕДЕЛЫ: ✕ — по очереди +limitDegrees / −limitDegrees. Турель не должна упираться и натягивать провода.
 *    Упирается — уменьши limitDegrees в Panels.
 *
 * D-pad ←/→ — угол ±15° (свободная проверка).
 * Итоговые числа из телеметрии впиши в Turret.java (в Panels они живут до перезапуска приложения).
 */
@Configurable
@TeleOp(name = "TurretCalibration", group = "!1Tests")
public class TurretCalibration extends NextFTCOpMode {
    public static double angleStep = 15;
    public static double centerStep = 0.002;
    public static double rangeStep = 1;

    private final Turret turret = Turret.INSTANCE;
    private GamepadEx pad;
    private double angle = 0;
    private boolean limitPositive = true;

    public TurretCalibration() {
        addComponents(new SubsystemComponent(turret), BindingsComponent.INSTANCE);
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        pad = Gamepads.gamepad1();
        angle = 0;
    }

    @Override
    public void onStartButtonPressed() {
        pad.triangle().whenBecomesTrue(() -> setAngle(0));
        pad.square().whenBecomesTrue(() -> setAngle(90));
        pad.circle().whenBecomesTrue(() -> setAngle(-90));
        pad.cross().whenBecomesTrue(() -> {
            setAngle(limitPositive ? Turret.limitDegrees : -Turret.limitDegrees);
            limitPositive = !limitPositive;
        });
        pad.dpadLeft().whenBecomesTrue(() -> setAngle(angle + angleStep));
        pad.dpadRight().whenBecomesTrue(() -> setAngle(angle - angleStep));

        pad.leftBumper().whenBecomesTrue(() ->
                Turret.centerServoPosition = Range.clip(Turret.centerServoPosition - centerStep, 0, 1));
        pad.rightBumper().whenBecomesTrue(() ->
                Turret.centerServoPosition = Range.clip(Turret.centerServoPosition + centerStep, 0, 1));
        pad.dpadUp().whenBecomesTrue(() -> Turret.servoRangeDegrees += rangeStep);
        pad.dpadDown().whenBecomesTrue(() -> Turret.servoRangeDegrees = Math.max(1, Turret.servoRangeDegrees - rangeStep));
        pad.share().whenBecomesTrue(() -> Turret.inverted = !Turret.inverted);

        turret.setTargetAngle(0);
        turret.setFrozen(false);
    }

    private void setAngle(double degrees) {
        angle = Range.clip(degrees, -Turret.limitDegrees, Turret.limitDegrees);
        turret.setTargetAngle(angle);
    }

    @Override
    public void onWaitForStart() {
        telemetry.addLine("Start — турель встанет на 0°. Порядок калибровки — в начале TurretCalibration.java");
        telemetry.update();
    }

    @Override
    public void onUpdate() {
        telemetry.addLine(String.format(Locale.US, "УГОЛ: %.0f°  (команда сейчас %.1f°)", angle, turret.getCommandedAngle()));
        telemetry.addLine("--- впиши в Turret.java ---");
        telemetry.addData("centerServoPosition", String.format(Locale.US, "%.4f", Turret.centerServoPosition));
        telemetry.addData("servoRangeDegrees", String.format(Locale.US, "%.1f", Turret.servoRangeDegrees));
        telemetry.addData("inverted", Turret.inverted);
        telemetry.addData("limitDegrees", Turret.limitDegrees);
        telemetry.addData("mirrorSecondServo", Turret.mirrorSecondServo + "  (если серво гудят/греются — проверь!)");
        telemetry.addData("servo position", String.format(Locale.US, "%.4f", turret.getServoPosition()));
        telemetry.addLine("△ 0°  □ +90° влево  ○ −90° вправо  ✕ пределы  ←→ ±" + angleStep + "°");
        telemetry.addLine("L1/R1 центр ∓/±  ↓/↑ масштаб (недокрут ↓ / перекрут ↑)  Share inverted");
        telemetry.update();
    }
}
