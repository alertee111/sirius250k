package org.firstinspires.ftc.teamcode.robot.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.robot.util.control.ShotBoost;
import org.firstinspires.ftc.teamcode.robot.opmodes.tests.ShooterLutTuner;
import org.firstinspires.ftc.teamcode.robot.aiming.AimMath;
import org.firstinspires.ftc.teamcode.robot.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.robot.aiming.FieldSideDetector;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.subsystems.Gate;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.PushArm;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;
import org.firstinspires.ftc.teamcode.robot.util.control.FeedReadiness;
import org.firstinspires.ftc.teamcode.robot.util.input.ButtonEvents;
import org.firstinspires.ftc.teamcode.robot.util.input.StickShaper;
import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsDrawing;

import dev.nextftc.bindings.Button;
import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.GamepadEx;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Один пилот, DualSense.
 * Шутер включён со старта, скорость по дистанции. Сторона цели выбирается автоматически по Y одометрии:
 * y > 72 — цель зеркалится по Y относительно midLine.
 *
 * Левый стик — езда, правый стик X — поворот, R3 (держать) — медленно, L3 — field/robot centric
 * R2 — шутер вкл/выкл, R2 держать — выключить
 * R1 (держать) — стрелять (гейт открыт + подача), L2 (держать) — интейк, L1 (держать) — выплюнуть
 * Крестовина ↑/↓ — шутер быстрее/медленнее на shooterTrimStep, ←/→ — турель левее/правее на turretTrimStepDeg
 * △ — push arm вверх/вниз, PS — сбросить обе поправки
 * □ — слежение турели вкл/выкл (выкл — турель прямо), ○ — сменить сторону вручную (авто-выбор выкл)
 * Тачпад (нажать) — авто-выбор стороны снова вкл
 * ✕ — гейт открыть/закрыть (без подачи, работает и при выключенном шутере)
 * Options / Share — сброс позы в правый / левый угол
 * Стрельба на ходу (shootOnMove) и «стартовали слева» (startedLeft) — в Panels.
 *
 * Panels: http://192.168.43.1:8001 — телеметрия, графики, поле (Field), настройки (Configurables).
 */
@Configurable
@TeleOp(group = "SoloAdil", name = "SoloAdil")
public class AdilTeleOp extends NextFTCOpMode {
    // --- Стартовая поза ---
    /** Стартовая поза, дюймы и градусы — конечная точка ShootThenPathAuto. */
    public static double startX = 7.0967;
    public static double startY = 100.3875;
    public static double startHeadingDeg = 90;
    /** true — стартовать с позы, где закончилась автономка, вместо startX/startY/startHeadingDeg. */
    public static boolean useAutoEndPose = false;

    // --- Турель ---
    /** Ближе этого турель держит последний угол, дюймы. */
    public static double nearGoalRadius = 15;
    /**
     * false — турель целится как в AimCheck: из текущей позы, без упреждения на ход (проверено, работает).
     * true — с упреждением (куда робот приедет к моменту прилёта мяча). Скорость шутера считает упреждение всегда.
     */
    public static boolean turretLeadOnMove = false;

    // --- Интейк / стрельба ---
    public static double intakePower = 1.0;
    public static double outtakePower = -1;

    // --- Авто-выбор стороны по Y (цель зеркалится по Y) ---
    public static boolean autoSide = true;
    /** Средняя линия, дюймы: сторона выбирается по Y робота, цель зеркалится по Y относительно неё. */
    public static double midLine = 72;
    /** Мёртвая зона ±, дюймы. */
    public static double sideHysteresis = 3;
    /** true: левая цель = зеркало правой относительно midLine; false: из FieldPoses.LEFT_GOAL_NEAR. */
    public static boolean mirrorLeftGoal = true;

    // --- Отдельная поза для скорости шутера (турель её не использует) ---
    /** true: робот стартовал слева → для скорости шутера поза зеркалится по X. */
    public static boolean startedLeft = false;
    /** Добавка к скорости шутера на зеркальной стороне, тики/сек. */
    public static double mirrorSideVelocityBoost = 0;
    /** Добавка к скорости шутера на стороне y < midLine (обычная цель), тики/сек. */
    public static double lowYSideVelocityBoost = 0;
    /** Добавка к скорости шутера, пока держишь R1 (стрельба), тики/сек. */
    public static double shootVelocityBoost = 100;
    /**
     * true — добавка shootVelocityBoost включается только ПОСЛЕ первого мяча (первый летит на обычной скорости,
     * 2-й и 3-й не проседают). false — добавка сразу при нажатии R1 (как было: первый летел сильнее).
     */
    public static boolean boostAfterFirstShot = true;
    /** Просадка скорости ниже цели, по которой считается, что мяч вылетел, тики/с. */
    public static double shotDetectDrop = 60;
    /**
     * Ещё добавка за КАЖДЫЙ следующий мяч, тики/с: 2-й +shootVelocityBoost, 3-й +step, 4-й +2·step, …
     * Последний недолетает — увеличь; перелетает — уменьши.
     */
    public static double nextBallBoost = 100;
    /** Примерное время между мячами при подаче подряд, мс: каждые столько — следующий мяч (если просадку не поймало). */
    public static double ballIntervalMs = 250;
    /** Добавка при стрельбе не больше этого, тики/с. */
    public static double maxShootBoost = 500;
    /** true: при стрельбе мячи подаются, только когда шутер на скорости — каждый мяч летит с одной скоростью. */
    public static boolean feedOnlyAtSpeed = false;   // false — подряд без пауз (просадку компенсирует ShotBoost)
    /** Пауза после нажатия R1: сначала открывается стоппер, через столько мс включаются интейк и трансфер. */
    public static double feedDelayMs = 350;
    /** Подача только когда |цель − скорость| меньше этого, тики/с (узкий коридор — мячи летят одинаково). */
    public static double feedTolerance = 20;
    /** …и скорость простояла в коридоре столько, мс (маховик успокоился после прошлого мяча). */
    public static double feedStableMs = 80;
    /** Мощность подачи при стрельбе (меньше — больше промежуток между мячами). */
    public static double shootFeedPower = 1.0;

    // --- Подстройка на ходу (крестовина, PS — сброс) ---
    /** Поправка к скорости шутера, тики/сек. Меняется кнопками, видна и правится в Panels. */
    public static double shooterTrim = 0;
    /** Поправка к углу турели, градусы (+ = левее). Меняется кнопками, видна и правится в Panels. */
    public static double turretTrimDeg = 0;
    /** Шаг поправки шутера за одно нажатие, тики/сек. */
    public static double shooterTrimStep = 10;
    /** Шаг поправки турели за одно нажатие, градусы. */
    public static double turretTrimStepDeg = 1;

    // --- Скорость цикла ---
    /** Телеметрия и поле — раз в столько циклов (меньше нагрузки → быстрее цикл → стабильнее шутер). 1 = каждый цикл. */
    public static int telemetryEveryLoops = 5;

    // Кнопки из аналоговых осей создаются один раз (иначе каждый запуск регистрирует новые)
    private static Button r2, l2;

    private final Drivetrain drivetrain = Drivetrain.INSTANCE;
    private final Intake intake = Intake.INSTANCE;
    private final Shooter shooter = Shooter.INSTANCE;
    private final Turret turret = Turret.INSTANCE;
    private final Gate gate = Gate.INSTANCE;
    private final PushArm pushArm = PushArm.INSTANCE;

    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();
    private final ElapsedTime loopTimer = new ElapsedTime();
    /** Сколько прошло с начала стрельбы (с открытия стоппера). */
    private final ElapsedTime shootTimer = new ElapsedTime();

    private GamepadEx pad;
    private StickShaper sticks;
    private boolean wasShooting = false;
    private final FeedReadiness feedReadiness = new FeedReadiness();
    private boolean feedReady = false;
    private int loopCounter = 0;

    private boolean shooterEnabled = true;
    private boolean tracking = true;
    private boolean fieldCentric = true;
    private boolean shootOnMove = true;
    /** Гейт открыт вручную кнопкой ✕. */
    private boolean gateManualOpen = false;

    private final FieldSideDetector turretSide = new FieldSideDetector(true);
    private final FieldSideDetector shooterSide = new FieldSideDetector(true);

    // Для телеметрии
    private Pose turretGoal = FieldPoses.rightGoalNear();
    private Pose shooterPose = new Pose(0, 0, 0), shooterGoal = FieldPoses.rightGoalNear();
    private double heldTurretAngle = 0, turretAngle = 0;
    private final ShotBoost shotBoost = new ShotBoost();
    private double distance = 0, predictedDistance = 0, shooterDistance = 0, shooterVelocity = 0;

    public AdilTeleOp() {
        addComponents(
                new PedroComponent(Constants::createFollower),   // первым: поза свежая для логики
                new SubsystemComponent(drivetrain, intake, turret, shooter, gate, pushArm),
                BindingsComponent.INSTANCE,
                BulkReadComponent.INSTANCE
        );
    }

    /** Стартовая поза: фиксированная (startX, startY, startHeadingDeg) или, если useAutoEndPose, — последняя поза автономки. */
    protected Pose startPose() {
        if (useAutoEndPose) return FieldPoses.teleOpStartPose;
        return new Pose(startX, startY, Math.toRadians(startHeadingDeg));
    }

    private Follower follower() {
        return PedroComponent.follower();
    }

    @Override
    public void onInit() {
        follower().setStartingPose(startPose());
        shooterTrim = 0;   // поправка крестовиной не тянется из прошлого запуска (иначе скорость «сама» не та)

        pad = Gamepads.gamepad1();
        sticks = new StickShaper(pad);
        if (r2 == null) r2 = pad.rightTrigger().greaterThan(0.5);
        if (l2 == null) l2 = pad.leftTrigger().greaterThan(0.5);
        // Кнопки, которые читаются через get() в onUpdate, создаём заранее (ленивые → иначе "Variable not updated")
        pad.rightBumper();
        pad.leftBumper();
        pad.rightStickButton();
    }

    private void bindControls() {
        // Шутер: нажать — вкл/выкл, держать — выкл
        ButtonEvents.pressAndHold(r2, () -> shooterEnabled = !shooterEnabled, () -> shooterEnabled = false);

        // Турель и цель
        pad.square().whenBecomesTrue(() -> tracking = !tracking);
        pad.circle().whenBecomesTrue(() -> {                 // ручная смена → автоматика выкл
            turretSide.toggle();
            autoSide = false;
        });
        pad.touchpad().whenBecomesTrue(() -> autoSide = true);   // тачпад — авто-выбор стороны снова вкл

        // Механизмы и езда
        pad.cross().whenBecomesTrue(() -> gateManualOpen = !gateManualOpen);   // гейт открыть/закрыть
        pad.triangle().whenBecomesTrue(pushArm::toggle);                       // push arm вверх/вниз
        pad.leftStickButton().whenBecomesTrue(() -> fieldCentric = !fieldCentric);
        pad.options().whenBecomesTrue(() -> drivetrain.setPose(FieldPoses.RIGHT_RESET_POSE));
        pad.share().whenBecomesTrue(() -> drivetrain.setPose(FieldPoses.LEFT_RESET_POSE));

        // Подстройка крестовиной (отклик вибрацией, что нажатие принято)
        pad.dpadUp().whenBecomesTrue(() -> trim(shooterTrimStep, 0));
        pad.dpadDown().whenBecomesTrue(() -> trim(-shooterTrimStep, 0));
        pad.dpadLeft().whenBecomesTrue(() -> trim(0, turretTrimStepDeg));
        pad.dpadRight().whenBecomesTrue(() -> trim(0, -turretTrimStepDeg));
        pad.ps().whenBecomesTrue(() -> {                     // PS — сбросить обе поправки
            shooterTrim = 0;
            turretTrimDeg = 0;
            gamepad1.rumble(300);
        });
    }

    private void trim(double shooterDelta, double turretDelta) {
        shooterTrim += shooterDelta;
        turretTrimDeg += turretDelta;
        gamepad1.rumble(80);
    }

    @Override
    public void onStartButtonPressed() {
        bindControls();   // кнопки работают только после старта, как раньше
        drivetrain.startTeleOp();
        turret.setFrozen(false);
        loopTimer.reset();
    }

    @Override
    public void onUpdate() {
        double loopMs = loopTimer.milliseconds();
        loopTimer.reset();

        sticks.update();

        // Поза уже обновлена PedroComponent в начале цикла
        drivetrain.driveWithSticks(sticks, fieldCentric, Drivetrain.speedScale(pad.rightStickButton().get()));

        updateTurret();
        updateShooter();
        updateGateAndIntake();
        // Команды механизмам уйдут на железо в periodic() подсистем

        if (++loopCounter >= Math.max(1, telemetryEveryLoops)) {
            loopCounter = 0;
            addTelemetry(loopMs);
        }
    }

    private void updateTurret() {
        Follower follower = follower();

        // y < midLine → правая (исходная) цель, y > midLine → зеркальная по Y
        if (autoSide) turretSide.update(follower.getPose().getY(), midLine, sideHysteresis);
        // Как в ShooterLutTuner: та же точка прицела, по которой снимались скорости (едет по краю в обратную сторону)
        turretGoal = shooterRefFor(turretSide.isRight(), follower.getPose());

        distance = AimMath.distance(follower, turretGoal);
        predictedDistance = AimMath.predictedDistance(follower, turretGoal);

        if (tracking) {
            // Как в AimCheck: из текущей позы (turretLeadOnMove = false)
            turretAngle = AngleUnit.normalizeDegrees(
                    AimMath.turretAngleToGoal(follower, turretGoal, shootOnMove && turretLeadOnMove));
            if (distance < nearGoalRadius) turretAngle = heldTurretAngle;
            else heldTurretAngle = turretAngle;
            turretAngle += turretTrimDeg;   // ручная поправка
        } else {
            turretAngle = 0;
        }

        turret.setTargetAngle(turretAngle);
    }

    /** Скорость шутера считается по отдельной позе (зеркальной по X, если стартовали слева). */
    private void updateShooter() {
        Follower follower = follower();
        Pose pose = follower.getPose();
        double vx = AimMath.vx(follower), vy = AimMath.vy(follower), omega = AimMath.omega(follower);

        if (startedLeft) {
            shooterPose = new Pose(2 * midLine - pose.getX(), pose.getY(), Math.PI - pose.getHeading());
            vx = -vx;
            omega = -omega;
        } else {
            shooterPose = pose;
        }

        if (autoSide) shooterSide.update(shooterPose.getY(), midLine, sideHysteresis);
        else shooterSide.setRight(turretSide.isRight());   // ручной режим — та же сторона, что у турели

        shooterGoal = shooterRefFor(shooterSide.isRight(), shooterPose);   // дистанция для скорости — до точки, по которой снята таблица
        shooterDistance = AimMath.distance(shooterPose, shooterGoal);
        double shooterPredictedDistance = AimMath.predictedDistance(shooterPose, vx, vy, omega, shooterGoal);

        shooterVelocity = Shooter.velocityForDistance(shootOnMove ? shooterPredictedDistance : shooterDistance);
        if (!shooterSide.isRight()) shooterVelocity += mirrorSideVelocityBoost;
        else shooterVelocity += lowYSideVelocityBoost;                     // y < midLine — на 50 меньше
        shooterVelocity += shooterTrim;                                     // ручная поправка
        shooterVelocity += shootBoostFor(shotBoost, pad.rightBumper().get() && shooterEnabled,
                shooterVelocity, shooter.getVelocity());                    // при стрельбе — добавка
        if (shooterEnabled) shooter.setTargetVelocity(shooterVelocity);
        else shooter.stop();
    }

    private void updateGateAndIntake() {
        // R1: стрельба — гейт открыт и подача (только при включённом шутере)
        boolean shooting = pad.rightBumper().get() && shooterEnabled;
        gate.setOpen(shooting || gateManualOpen);   // ✕ — открыт вручную

        if (shooting && !wasShooting) shootTimer.reset();   // R1 только что нажат — стоппер открывается сейчас
        wasShooting = shooting;

        // Скорость стоит в узком коридоре достаточно долго → можно подавать следующий мяч
        feedReady = feedReadiness.update(shooter.getTargetVelocity(), shooter.getVelocity(), feedTolerance, feedStableMs);

        if (shooting) {
            // Сначала стоппер успевает открыться, потом подача.
            // Мяч вылетел → скорость просела → подача сразу стоп, пока маховик не восстановится и не успокоится.
            boolean gateReady = shootTimer.milliseconds() >= feedDelayMs;
            boolean atSpeed = !feedOnlyAtSpeed || feedReady;
            if (gateReady && atSpeed) intake.setPower(shootFeedPower);
            else intake.stop();
        }
        else if (l2.get()) intake.setPower(intakePower);
        else if (pad.leftBumper().get()) intake.setPower(outtakePower);
        else intake.stop();
    }

    /** Правая цель — из FieldPoses; левая — её зеркало по Y относительно midLine (или FieldPoses, если mirrorLeftGoal выкл). */
    /** Добавка к скорости при стрельбе: после первого мяча (boostAfterFirstShot) или сразу. Общая с ShooterLutTuner. */
    public static double shootBoostFor(ShotBoost boost, boolean shooting, double baseTarget, double velocity) {
        double after = boost.update(shooting, baseTarget, velocity, shotDetectDrop,
                shootVelocityBoost, nextBallBoost, ballIntervalMs, maxShootBoost);
        if (!shooting) return 0;
        return boostAfterFirstShot ? after : shootVelocityBoost;
    }

    /**
     * Точка для дистанции шутера (скорость по формуле) — РОВНО та же, по которой снимались точки в ShooterLutTuner
     * (там точка едет по краю в обратную сторону — ShooterLutTuner.aimReversed, плюс aimShiftX).
     * Иначе дистанция в телеопе другая, чем при съёмке, и скорость не та.
     */
    public static Pose shooterRefFor(boolean rightSide, Pose robot) {
        boolean farSide = ShooterLutTuner.aimReversed ? !FieldPoses.goalAimFarSide : FieldPoses.goalAimFarSide;
        Pose p = FieldPoses.aimPoint(goalFor(rightSide), robot, farSide);
        return new Pose(p.getX() + ShooterLutTuner.aimShiftX, p.getY());
    }

    /** Точка прицела турели: передний край корзины, сдвигается вместе с роботом (FieldPoses.aimPoint). */
    public static Pose aimPointFor(boolean rightSide, Pose robot) {
        return FieldPoses.aimPoint(goalFor(rightSide), robot);
    }

    /** Центр корзины. */
    public static Pose goalFor(boolean rightSide) {
        if (rightSide) return FieldPoses.rightGoalNear();
        if (mirrorLeftGoal) return AimMath.mirrorY(FieldPoses.rightGoalNear(), midLine);
        return FieldPoses.LEFT_GOAL_NEAR;
    }

    /** Телеметрия в Driver Hub + Panels. */
    private void addTelemetry(double loopMs) {
        Pose pose = drivetrain.pose();
        data("loopHz", loopMs > 0 ? 1000.0 / loopMs : 0);
        data("shooter enabled", shooterEnabled);
        data("tracking", tracking);
        data("fieldCentric", fieldCentric);
        data("shootOnMove", shootOnMove);
        data("goal right", turretSide.isRight());
        data("autoSide", autoSide);
        data("x", pose.getX());
        data("y", pose.getY());
        data("heading", Math.toDegrees(pose.getHeading()));
        data("shooter target", shooterVelocity);
        data("shooter trim", shooterTrim);
        data("turret trim deg", turretTrimDeg);
        data("shooter velocity", shooter.getVelocity());
        data("shooter power", shooter.getPower());
        data("shooter I power", shooter.getIntegralPower());
        data("shooter at speed", shooter.atTarget());
        data("feed ready", feedReady);
        data("gate open", gate.isOpen());
        data("gate manual (✕)", gateManualOpen);
        data("push arm up", pushArm.isUp());
        data("distance", distance);
        data("predicted distance", predictedDistance);
        data("turret angle", turretAngle);
        data("turret commanded", turret.getCommandedAngle());
        data("turret servo pos", turret.getServoPosition());
        data("turret goal", String.format("%.1f, %.1f", turretGoal.getX(), turretGoal.getY()));
        data("startedLeft", startedLeft);
        data("shooter pose", String.format("%.1f, %.1f", shooterPose.getX(), shooterPose.getY()));
        data("shooter goal", String.format("%.1f, %.1f", shooterGoal.getX(), shooterGoal.getY()));
        data("shooter distance", shooterDistance);
        telemetry.update();
        panels.update();

        drawField(pose);
    }

    private void data(String key, Object value) {
        telemetry.addData(key, value);
        panels.addData(key, value);
    }

    /**
     * Вкладка Field в Panels: робот (белый), цель турели (жёлтая), прицел турели (зелёный — следит, серый — выкл),
     * цель для скорости шутера (оранжевая, если отличается от цели турели).
     */
    private void drawField(Pose pose) {
        PanelsDrawing.point(turretGoal, 3, "gold");
        if (AimMath.distance(shooterGoal, turretGoal) > 0.5) PanelsDrawing.point(shooterGoal, 2, "orange");
        PanelsDrawing.line(pose, turretGoal, "rgba(255,215,0,0.4)", 0.5);
        PanelsDrawing.ray(pose, turret.getCommandedAngle() - AimMath.turretZeroOffsetDeg,
                Math.max(12, distance),
                tracking ? "lime" : "gray", 1.2);
        PanelsDrawing.robot(pose, shooterEnabled ? "white" : "gray");
        PanelsDrawing.update();
    }
}
