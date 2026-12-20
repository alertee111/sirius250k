package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.robot.aiming.AimMath;
import org.firstinspires.ftc.teamcode.robot.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.robot.aiming.FieldSideDetector;
import org.firstinspires.ftc.teamcode.robot.opmodes.teleop.AdilTeleOp;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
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
 * Проверка прицела турели (делать ПОСЛЕ TurretCalibration и OdometryCheck).
 * Турель всё время смотрит на мишень, шутер выключен.
 *
 * СТАРТ: робот прижать в правый угол поля так же, как для кнопки Options в SoloAdil
 * (поза startX/startY/startHeadingDeg — по умолчанию FieldPoses.RIGHT_RESET_POSE = 6.1, 9.1, 0°).
 * Своя точка — поменяй startX/startY/startHeadingDeg в Panels до Init. ✕ — снова поставить позу = старт
 * (поставил робота обратно в стартовую точку — нажал ✕).
 *
 * ТОЧКА ПРИЦЕЛА плавно едет по переднему (нижнему) краю корзины — фиолетовая линия — линейно по X робота,
 * в дальнюю от робота сторону: сдвиг = сдвиг робота по X × goalHalfWidth / goalAimSpan (FieldPoses.aimPoint).
 * goalAimSpan и goalAimFarSide — в Panels.
 * Край настраивается: ↑/↓ — ближе к центру / к роботу (goalFrontOffset),
 * L1 — левый конец короче (goalHalfWidth), R1 — правый короче (goalHalfWidthRight); с зажатым L2 — длиннее.
 *
 * PANELS (http://192.168.43.1:8001): вкладка Field — робот, мишень, жёлтая линия «куда надо смотреть»,
 * зелёный луч «куда турель повёрнута по команде». Расходятся — турель упёрлась в предел или не успевает.
 * Робот на поле в Panels должен стоять там же, где на самом деле, — иначе сначала одометрия.
 * Сам прицел проверяется глазами на роботе. Telemetry/Graph — угол, команда, ошибка, дистанция.
 *
 * 1. Встань в 2–3 м от мишени. Турель смотрит мимо на одну и ту же величину → D-pad ←/→ двигает
 *    AimMath.turretZeroOffsetDeg (+ = левее). Подобранное число впиши в AimMath.java.
 * 2. Покрути робота на месте (правый стик). Турель должна держать мишень.
 *    Уходит при повороте → масштаб турели (TurretCalibration) или офсеты Pinpoint (PinpointOffsetFinder).
 * 3. Проверь из нескольких мест поля. Мажет по-разному из разных мест → координаты мишени в FieldPoses.
 *
 * Левый стик — езда, правый X — поворот, R3 — медленно, ○ — сменить мишень.
 * В Panels на поле: робот, мишень, луч турели.
 */
@Configurable
@TeleOp(name = "AimCheck", group = "!1Tests")
public class AimCheck extends NextFTCOpMode {
    public static double offsetStep = 0.5;
    /** Шаг сдвига точки прицела, дюймы. */
    public static double goalStep = 1;
    /** Стартовая поза, дюймы и градусы. По умолчанию — правый угол (как Options в SoloAdil). */
    public static double startX = 6.1;
    public static double startY = 9.1;
    public static double startHeadingDeg = 0;

    private final Drivetrain drivetrain = Drivetrain.INSTANCE;
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private final Turret turret = Turret.INSTANCE;
    private final FieldSideDetector side = new FieldSideDetector(true);

    private GamepadEx pad;
    private StickShaper sticks;
    private boolean autoSide = true;

    public AimCheck() {
        addComponents(
                new PedroComponent(Constants::createFollower),
                new SubsystemComponent(drivetrain, turret),
                BindingsComponent.INSTANCE,
                BulkReadComponent.INSTANCE
        );
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        PedroComponent.follower().setStartingPose(startPose());
        pad = Gamepads.gamepad1();
        sticks = new StickShaper(pad);
        pad.rightStickButton();
        autoSide = true;
    }

    @Override
    public void onStartButtonPressed() {
        pad.dpadLeft().whenBecomesTrue(() -> AimMath.turretZeroOffsetDeg += offsetStep);
        pad.dpadRight().whenBecomesTrue(() -> AimMath.turretZeroOffsetDeg -= offsetStep);
        pad.circle().whenBecomesTrue(() -> {
            side.toggle();
            autoSide = false;
        });
        // Передний край корзины (фиолетовая линия в Panels): ↑/↓ — ближе к центру / к роботу, L1/R1 — уже / шире
        pad.dpadUp().whenBecomesTrue(() -> FieldPoses.goalFrontOffset = Math.max(0, FieldPoses.goalFrontOffset - goalStep));
        pad.dpadDown().whenBecomesTrue(() -> FieldPoses.goalFrontOffset += goalStep);
        // L1 — левый конец края (каждое нажатие короче на шаг, с L2 — длиннее), R1 — правый конец так же
        pad.leftBumper().whenBecomesTrue(() -> FieldPoses.goalHalfWidth =
                Math.max(0, FieldPoses.goalHalfWidth + (gamepad1.left_trigger > 0.5 ? goalStep : -goalStep)));
        pad.rightBumper().whenBecomesTrue(() -> FieldPoses.goalHalfWidthRight =
                Math.max(0, FieldPoses.goalHalfWidthRight + (gamepad1.left_trigger > 0.5 ? goalStep : -goalStep)));
        pad.cross().whenBecomesTrue(() -> {
            drivetrain.setPose(startPose());
            gamepad1.rumble(200);
        });
        pad.options().whenBecomesTrue(() -> drivetrain.setPose(FieldPoses.RIGHT_RESET_POSE));
        pad.share().whenBecomesTrue(() -> drivetrain.setPose(FieldPoses.LEFT_RESET_POSE));
        drivetrain.startTeleOp();
        turret.setFrozen(false);
    }

    private static Pose startPose() {
        return new Pose(startX, startY, Math.toRadians(startHeadingDeg));
    }

    /** До Start: видно на поле в Panels, где робот считает себя, — сверить с реальностью. */
    @Override
    public void onWaitForStart() {
        Pose pose = PedroComponent.follower().getPose();
        Pose goal = AdilTeleOp.aimPointFor(side.isRight(), pose);
        telemetry.addLine(String.format(Locale.US, "СТАРТ: x %.1f  y %.1f  курс %.0f°  (startX/Y/HeadingDeg в Panels)",
                startX, startY, startHeadingDeg));
        telemetry.addLine("Прижми робота в эту точку (по умолчанию — правый угол, как Options в SoloAdil).");
        telemetry.addLine("Поменял старт в Panels — перезапусти Init.");
        telemetry.addLine("Panels: http://192.168.43.1:8001 → Field");
        telemetry.update();
        PanelsDrawing.point(goal, 3, "gold");
        PanelsDrawing.line(pose, goal, "rgba(255,215,0,0.5)", 0.5);
        PanelsDrawing.robot(pose, "white");
        PanelsDrawing.update();
    }

    @Override
    public void onUpdate() {
        sticks.update();
        drivetrain.driveWithSticks(sticks, true, Drivetrain.speedScale(pad.rightStickButton().get()));

        Follower follower = PedroComponent.follower();
        Pose pose = follower.getPose();
        if (autoSide) side.update(pose.getY(), AdilTeleOp.midLine, AdilTeleOp.sideHysteresis);
        Pose center = AdilTeleOp.goalFor(side.isRight());
        Pose goal = AdilTeleOp.aimPointFor(side.isRight(), pose);   // точка на переднем краю, едет за роботом

        double angle = AngleUnit.normalizeDegrees(AimMath.turretAngleToGoal(follower, goal, false));
        turret.setTargetAngle(angle);
        double distance = AimMath.distance(follower, goal);

        telemetry.addLine(String.format(Locale.US, "КРАЙ: offset %.1f  влево %.1f  вправо %.1f  span %.0f  (впиши в FieldPoses)",
                FieldPoses.goalFrontOffset, FieldPoses.goalHalfWidth, FieldPoses.goalHalfWidthRight, FieldPoses.goalAimSpan));
        data("сдвиг точки по краю", String.format(Locale.US, "%+.1f\"", goal.getX() - center.getX()));
        telemetry.addLine(String.format(Locale.US, "turretZeroOffsetDeg = %.1f   (впиши в AimMath)", AimMath.turretZeroOffsetDeg));
        data("мишень", String.format(Locale.US, "%s (%.1f, %.1f)%s",
                side.isRight() ? "правая" : "левая", goal.getX(), goal.getY(), autoSide ? "" : " вручную"));
        data("дистанция", String.format(Locale.US, "%.1f\"", distance));
        data("угол на мишень", String.format(Locale.US, "%.1f°", angle));
        data("турель (команда)", String.format(Locale.US, "%.1f°", turret.getCommandedAngle()));
        if (Math.abs(angle) > Turret.limitDegrees)
            telemetry.addLine("! мишень за пределом поворота турели — разверни робота");
        data("поза", String.format(Locale.US, "x %.1f  y %.1f  %.0f°",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading())));
        telemetry.addLine("↑/↓ край ближе к центру / к роботу  L1 левый / R1 правый конец короче (L2+ — длиннее)  " + goalStep + "\"");
        telemetry.addLine("←/→ ноль турели ±" + offsetStep + "°  ○ мишень  ✕ поза = старт  Options/Share — углы");
        telemetry.update();

        // Графики в Panels (числа, не строки)
        panels.addData("turretZeroOffsetDeg", AimMath.turretZeroOffsetDeg);
        panels.addData("aim angle", angle);
        panels.addData("turret commanded", turret.getCommandedAngle());
        panels.addData("aim error", angle - turret.getCommandedAngle());
        panels.addData("distance", distance);

        // Передний край корзины (по нему ездит точка прицела)
        double frontY = goal.getY();
        PanelsDrawing.line(new Pose(center.getX() - FieldPoses.goalHalfWidth, frontY),
                new Pose(center.getX() + FieldPoses.goalHalfWidthRight, frontY), "purple", 1.5);
        PanelsDrawing.point(center, 1.5, "orange");   // центр корзины — по нему скорость шутера
        PanelsDrawing.point(goal, 3, "gold");
        PanelsDrawing.line(pose, goal, "rgba(255,215,0,0.5)", 0.5);   // куда надо смотреть
        PanelsDrawing.ray(pose, turret.getCommandedAngle() - AimMath.turretZeroOffsetDeg,
                Math.max(12, distance), "lime", 1.2);
        PanelsDrawing.robot(pose, "white");
        PanelsDrawing.update();
    }

    private void data(String key, String value) {
        telemetry.addData(key, value);
    }
}
