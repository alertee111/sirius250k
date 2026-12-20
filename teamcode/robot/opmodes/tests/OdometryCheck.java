package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.util.input.StickShaper;
import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsDrawing;

import java.util.Locale;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.GamepadEx;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Проверка одометрии: почему прицел турели со временем уезжает.
 * ✕ — поставить метку (текущая поза = точка отсчёта). Дальше видно, насколько поза ушла от метки.
 *
 * Тест 1 — МАСШТАБ: поставь робота бортом вдоль шва плиток, ✕, проедь РОВНО вперёд N плиток (стик медленно, R3),
 *          сравни «пройдено по прямой» с реальным (1 плитка = 23.625", 4 плитки = 94.5").
 *          Ошибка > 1–2% → неправильный encoderResolution подов в Constants.
 * Тест 2 — ОФСЕТЫ: ✕, покрути робота на месте 5 оборотов, остановись.
 *          dx/dy должны остаться < 1". Если уехало больше → офсеты подов неверные (PinpointOffsetFinder).
 * Тест 3 — ПЕТЛЯ: поставь робота в угол/к стенке, ✕, поезди ~30 с как в матче, верни ТОЧНО в ту же точку.
 *          Это и есть дрейф за матч. Большой при хороших тестах 1–2 → проскальзывание/удары.
 *
 * Левый стик — езда, правый X — поворот, R3 (держать) — медленно.
 */
@Configurable
@TeleOp(name = "OdometryCheck", group = "!1Tests")
public class OdometryCheck extends NextFTCOpMode {
    /** Длина плитки поля, дюймы. */
    public static double tileInches = 23.625;

    private final Drivetrain drivetrain = Drivetrain.INSTANCE;
    private GamepadEx pad;
    private StickShaper sticks;

    private Pose mark = new Pose(0, 0, 0), last = null;
    private double pathLength = 0, totalTurnDeg = 0;

    public OdometryCheck() {
        addComponents(
                new PedroComponent(Constants::createFollower),
                new SubsystemComponent(drivetrain),
                BindingsComponent.INSTANCE,
                BulkReadComponent.INSTANCE
        );
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        PedroComponent.follower().setStartingPose(new Pose(72, 72, 0));
        pad = Gamepads.gamepad1();
        sticks = new StickShaper(pad);
        pad.rightStickButton();
    }

    @Override
    public void onStartButtonPressed() {
        pad.cross().whenBecomesTrue(this::setMark);
        drivetrain.startTeleOp();
        setMark();
    }

    private void setMark() {
        mark = drivetrain.pose();
        last = mark;
        pathLength = 0;
        totalTurnDeg = 0;
        gamepad1.rumble(200);
    }

    @Override
    public void onUpdate() {
        sticks.update();
        drivetrain.driveWithSticks(sticks, false, Drivetrain.speedScale(pad.rightStickButton().get()));

        Pose pose = drivetrain.pose();
        if (last != null) {
            pathLength += Math.hypot(pose.getX() - last.getX(), pose.getY() - last.getY());
            totalTurnDeg += Math.toDegrees(angleDiff(pose.getHeading(), last.getHeading()));
        }
        last = pose;

        double dx = pose.getX() - mark.getX();
        double dy = pose.getY() - mark.getY();
        double straight = Math.hypot(dx, dy);
        double dHeading = Math.toDegrees(angleDiff(pose.getHeading(), mark.getHeading()));

        telemetry.addLine("✕ — метка. Тесты описаны в начале OdometryCheck.java");
        telemetry.addLine(String.format(Locale.US, "От метки: dx %+.2f\"  dy %+.2f\"  поворот %+.1f°", dx, dy, dHeading));
        telemetry.addLine(String.format(Locale.US, "Пройдено по прямой: %.2f\" (= %.3f плитки)", straight, straight / tileInches));
        telemetry.addLine(String.format(Locale.US, "Путь всего: %.1f\"   Повернул всего: %.0f° (%.2f об.)",
                pathLength, totalTurnDeg, totalTurnDeg / 360));
        telemetry.addLine(String.format(Locale.US, "Поза: x %.2f  y %.2f  heading %.1f°",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading())));
        telemetry.addLine("");
        telemetry.addLine("1) Прямо N плиток → «по прямой» = N×" + tileInches + "\" (±1–2%)");
        telemetry.addLine("2) 5 оборотов на месте → dx, dy < 1\"");
        telemetry.addLine("3) Петля и обратно в точку → dx, dy, поворот ≈ 0");
        telemetry.update();

        // Panels → Field: метка (жёлтая) и робот
        PanelsDrawing.point(mark, 2, "gold");
        PanelsDrawing.line(mark, pose, "rgba(255,215,0,0.5)", 0.5);
        PanelsDrawing.robot(pose, "white");
        PanelsDrawing.update();
    }

    /** Разница углов a − b в диапазоне (−π, π]. */
    private static double angleDiff(double a, double b) {
        double d = a - b;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d <= -Math.PI) d += 2 * Math.PI;
        return d;
    }
}
