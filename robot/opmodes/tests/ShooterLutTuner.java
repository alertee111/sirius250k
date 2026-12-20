package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.robot.aiming.AimMath;
import org.firstinspires.ftc.teamcode.robot.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.robot.aiming.FieldSideDetector;
import org.firstinspires.ftc.teamcode.robot.opmodes.teleop.AdilTeleOp;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.subsystems.Gate;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.robot.util.control.FeedReadiness;
import org.firstinspires.ftc.teamcode.robot.util.control.ShotBoost;
import org.firstinspires.ftc.teamcode.robot.util.input.StickShaper;
import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsDrawing;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import dev.nextftc.bindings.Button;
import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.GamepadEx;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Подбор таблицы «дистанция → скорость шутера» (VELOCITY_BY_DISTANCE в Shooter).
 * Едешь как в SoloAdil, турель сама целится, скорость шутера задаёшь руками.
 * Нашёл скорость, с которой стабильно попадает, — △ записывает точку (дистанция, скорость).
 * Внизу экрана — готовые строки .add(...) для Shooter.java, отсортированные по дистанции.
 *
 * Скорость, которую ты подбираешь, = значение для таблицы. Поверх неё добавляются те же поправки,
 * что в телеопе (сторона поля, +shootVelocityBoost при R1), поэтому таблица сработает в SoloAdil как здесь.
 * Позу и стартовую точку берёт из настроек AdilTeleOp.
 *
 *   Левый стик — езда, правый X — поворот, R3 (держать) — медленно
 *   R2 — шутер вкл/выкл
 *   D-pad ↑/↓ — скорость ±10, →/← — ±50
 *   □ — скорость = текущее значение из таблицы для этой дистанции
 *   R1 (держать) — стрелять, L2 (держать) — интейк, L1 (держать) — выплюнуть
 *   △ — записать точку, ✕ — удалить последнюю
 *   ○ — сменить сторону цели вручную
 *   Options / Share — сброс позы в правый / левый угол
 */
@Configurable
@TeleOp(name = "ShooterLutTuner", group = "!1Tests")
public class ShooterLutTuner extends NextFTCOpMode {
    public static double smallStep = 10;
    public static double bigStep = 50;
    /** Сдвиг точки прицела от центра края корзины по X, дюймы (минус — левее). */
    public static double aimShiftX = 0;
    /** true — точка прицела едет по краю в обратную сторону, чем в телеопе. */
    public static boolean aimReversed = true;
    /** false — стреляет подряд без пауз; true — каждый мяч ждёт, пока скорость шутера восстановится (как в телеопе). */
    public static boolean feedOnlyAtSpeed = false;
    /** Тиков на оборот вала мотора — только для показа RPM. */
    public static double ticksPerRev = 28;

    // Аналоговые кнопки создаются один раз (иначе каждый запуск регистрирует новые)
    private static Button r2, l2;
    /** Точки живут до перезапуска приложения — можно снимать за несколько запусков. */
    private static final List<double[]> points = new ArrayList<>();

    private final Drivetrain drivetrain = Drivetrain.INSTANCE;
    private final Intake intake = Intake.INSTANCE;
    private final Shooter shooter = Shooter.INSTANCE;
    private final Turret turret = Turret.INSTANCE;
    private final Gate gate = Gate.INSTANCE;

    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private final ElapsedTime shootTimer = new ElapsedTime();
    private final FeedReadiness feedReadiness = new FeedReadiness();
    private final ShotBoost shotBoost = new ShotBoost();
    private final FieldSideDetector side = new FieldSideDetector(true);

    private GamepadEx pad;
    private StickShaper sticks;
    private boolean shooterOn = false, autoSide = true, wasShooting = false;
    private double baseVelocity;
    private double shooterDistance = 0, turretDistance = 0, commanded = 0;
    private String lastAction = "";

    public ShooterLutTuner() {
        addComponents(
                new PedroComponent(Constants::createFollower),
                new SubsystemComponent(drivetrain, intake, turret, shooter, gate),
                BindingsComponent.INSTANCE,
                BulkReadComponent.INSTANCE
        );
    }

    private Follower follower() {
        return PedroComponent.follower();
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        // Старт как в AimCheck (правый угол, как Options) — робот ставится так же
        follower().setStartingPose(new Pose(AimCheck.startX, AimCheck.startY, Math.toRadians(AimCheck.startHeadingDeg)));

        pad = Gamepads.gamepad1();
        sticks = new StickShaper(pad);
        if (r2 == null) r2 = pad.rightTrigger().greaterThan(0.5);
        if (l2 == null) l2 = pad.leftTrigger().greaterThan(0.5);
        // Читаются через get() в onUpdate — создаём заранее
        pad.rightBumper();
        pad.leftBumper();
        pad.rightStickButton();

        baseVelocity = Shooter.velocityForDistance(50);
        shooterOn = false;
        autoSide = true;
    }

    @Override
    public void onStartButtonPressed() {
        r2.whenBecomesTrue(() -> shooterOn = !shooterOn);
        pad.dpadUp().whenBecomesTrue(() -> step(smallStep));
        pad.dpadDown().whenBecomesTrue(() -> step(-smallStep));
        pad.dpadRight().whenBecomesTrue(() -> step(bigStep));
        pad.dpadLeft().whenBecomesTrue(() -> step(-bigStep));
        pad.square().whenBecomesTrue(() -> {
            baseVelocity = Math.round(Shooter.velocityForDistance(shooterDistance));
            lastAction = "скорость из таблицы";
        });
        pad.triangle().whenBecomesTrue(this::recordPoint);
        pad.cross().whenBecomesTrue(() -> {
            if (!points.isEmpty()) {
                double[] p = points.remove(points.size() - 1);
                lastAction = String.format(Locale.US, "удалено: %.0f\" → %.0f", p[0], p[1]);
            }
        });
        pad.circle().whenBecomesTrue(() -> {
            side.toggle();
            autoSide = false;
        });
        pad.options().whenBecomesTrue(() -> drivetrain.setPose(FieldPoses.RIGHT_RESET_POSE));
        pad.share().whenBecomesTrue(() -> drivetrain.setPose(FieldPoses.LEFT_RESET_POSE));

        drivetrain.startTeleOp();
        turret.setFrozen(false);
    }

    private void step(double delta) {
        baseVelocity = Math.max(0, baseVelocity + delta);
        gamepad1.rumble(60);
    }

    private void recordPoint() {
        double d = Math.round(shooterDistance * 10) / 10.0;
        points.add(new double[]{d, baseVelocity});
        points.sort((a, b) -> Double.compare(a[0], b[0]));
        lastAction = String.format(Locale.US, "записано: %.1f\" → %.0f", d, baseVelocity);
        RobotLog.i("ShooterLutTuner: .add(%.1f, %.0f)", d, baseVelocity);
        gamepad1.rumble(300);
    }

    @Override
    public void onUpdate() {
        sticks.update();
        drivetrain.driveWithSticks(sticks, true, Drivetrain.speedScale(pad.rightStickButton().get()));

        Follower follower = follower();
        Pose pose = follower.getPose();

        // Цель — как в телеопе: сторона по Y, левая цель — зеркало правой
        if (autoSide) side.update(pose.getY(), AdilTeleOp.midLine, AdilTeleOp.sideHysteresis);
        // Прицел — в центр переднего края корзины (не едет по фиолетовой линии)
        Pose goal = aimPoint(pose);

        turretDistance = AimMath.distance(follower, goal);
        turret.setTargetAngle(AimMath.turretAngleToGoal(follower, goal, false) + AdilTeleOp.turretTrimDeg);

        // Дистанция для скорости — так же, как в телеопе (зеркало по X, если startedLeft)
        Pose shooterPose = AdilTeleOp.startedLeft
                ? new Pose(2 * AdilTeleOp.midLine - pose.getX(), pose.getY(), Math.PI - pose.getHeading())
                : pose;
        // до точки прицела (оранжевая) — та же функция, что в телеопе
        shooterDistance = AimMath.distance(shooterPose, AdilTeleOp.shooterRefFor(side.isRight(), shooterPose));

        // Те же поправки, что в телеопе, поверх значения из таблицы
        boolean r1 = pad.rightBumper().get();
        commanded = baseVelocity
                + (side.isRight() ? AdilTeleOp.lowYSideVelocityBoost : AdilTeleOp.mirrorSideVelocityBoost);
        // Добавка при стрельбе — как в телеопе: после первого мяча (AdilTeleOp.boostAfterFirstShot)
        commanded += AdilTeleOp.shootBoostFor(shotBoost, r1 && shooterOn, commanded, shooter.getVelocity());
        if (shooterOn) shooter.setTargetVelocity(commanded);
        else shooter.stop();

        // Подача — как в телеопе
        boolean shooting = r1 && shooterOn;
        gate.setOpen(shooting);
        if (shooting && !wasShooting) shootTimer.reset();
        wasShooting = shooting;
        boolean feedReady = feedReadiness.update(shooter.getTargetVelocity(), shooter.getVelocity(),
                AdilTeleOp.feedTolerance, AdilTeleOp.feedStableMs);

        if (shooting) {
            boolean gateReady = shootTimer.milliseconds() >= AdilTeleOp.feedDelayMs;
            // feedOnlyAtSpeed = false → подаёт подряд, не ждёт, пока скорость восстановится после мяча
            if (gateReady && (!feedOnlyAtSpeed || feedReady)) intake.setPower(AdilTeleOp.shootFeedPower);
            else intake.stop();
        } else if (l2.get()) intake.setPower(AdilTeleOp.intakePower);
        else if (pad.leftBumper().get()) intake.setPower(AdilTeleOp.outtakePower);
        else intake.stop();

        show(pose, feedReady);
    }

    private void show(Pose pose, boolean feedReady) {
        double lut = Shooter.velocityForDistance(shooterDistance);
        telemetry.addLine(String.format(Locale.US, "ДИСТАНЦИЯ: %.1f\"   СКОРОСТЬ: %.0f t/s (%.0f RPM)",
                shooterDistance, baseVelocity, baseVelocity * 60 / ticksPerRev));
        data("шутер", shooterOn ? "ВКЛ" : "выкл (R2)");
        data("в таблице сейчас", String.format(Locale.US, "%.0f (разница %+.0f)", lut, baseVelocity - lut));
        data("команда с поправками", String.format(Locale.US, "%.0f", commanded));
        data("факт скорость", String.format(Locale.US, "%.0f", shooter.getVelocity()));
        data("feed ready", feedReady);
        data("мяч по счёту / поймано просадок", shotBoost.getBall() + " / " + shotBoost.getShots());
        data("цель", (side.isRight() ? "правая" : "левая") + (autoSide ? "" : " (вручную)"));
        data("дистанция турели", String.format(Locale.US, "%.1f", turretDistance));
        data("x / y / heading", String.format(Locale.US, "%.1f / %.1f / %.0f°",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading())));
        if (!lastAction.isEmpty()) telemetry.addLine("» " + lastAction);
        telemetry.addLine("↑↓ ±" + smallStep + "  →← ±" + bigStep + "  □ из таблицы  △ записать  ✕ удалить");

        telemetry.addLine("--- точки для Shooter.VELOCITY_BY_DISTANCE (" + points.size() + ") ---");
        for (double[] p : points) {
            telemetry.addLine(String.format(Locale.US, ".add(%.1f, %.0f)", p[0], p[1]));
        }
        // Числа для графиков Panels — уйдут тем же telemetry.update()
        panels.addData("graph distance", shooterDistance);
        panels.addData("graph base velocity", baseVelocity);
        panels.addData("graph velocity", shooter.getVelocity());
        panels.addData("graph target", shooter.getTargetVelocity());
        telemetry.update();

        // Panels → Field: робот, центр корзины (оранжевый), точка прицела (жёлтая), луч турели
        Pose aim = aimPoint(pose);
        double cx = AdilTeleOp.goalFor(side.isRight()).getX();
        PanelsDrawing.line(new Pose(cx - FieldPoses.goalHalfWidth, aim.getY()),
                new Pose(cx + FieldPoses.goalHalfWidthRight, aim.getY()), "purple", 1.5);   // край, по нему едет точка
        PanelsDrawing.point(aim, 3, "gold");
        PanelsDrawing.point(aim, 1.5, "orange");   // от неё дистанция для скорости = точка прицела
        PanelsDrawing.line(pose, aim, "rgba(255,215,0,0.5)", 0.5);
        PanelsDrawing.ray(pose, turret.getCommandedAngle() - AimMath.turretZeroOffsetDeg,
                Math.max(12, turretDistance), shooterOn ? "lime" : "gray", 1.2);
        PanelsDrawing.robot(pose, shooterOn ? "white" : "gray");
        PanelsDrawing.update();
    }

    /**
     * Точка прицела едет по фиолетовой линии за роботом, но в ОБРАТНУЮ сторону, чем в телеопе/AimCheck
     * (aimReversed = true). Плюс сдвиг aimShiftX (минус — левее).
     */
    private Pose aimPoint(Pose robot) {
        boolean farSide = aimReversed ? !FieldPoses.goalAimFarSide : FieldPoses.goalAimFarSide;
        Pose p = FieldPoses.aimPoint(AdilTeleOp.goalFor(side.isRight()), robot, farSide);
        return new Pose(p.getX() + aimShiftX, p.getY());
    }

    private void data(String key, Object value) {
        telemetry.addData(key, value);
    }
}
