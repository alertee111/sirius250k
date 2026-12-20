package org.firstinspires.ftc.teamcode.robot;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.LinkedHashSet;
import java.util.Set;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.aiming.AimMath;
import org.firstinspires.ftc.teamcode.robot.aiming.AimMode;
import org.firstinspires.ftc.teamcode.robot.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.robot.aiming.GoalSelector;
import org.firstinspires.ftc.teamcode.robot.subsystems.Drivetrain;
import org.firstinspires.ftc.teamcode.robot.subsystems.Gate;
import org.firstinspires.ftc.teamcode.robot.subsystems.Intake;
import org.firstinspires.ftc.teamcode.robot.subsystems.PushArm;
import org.firstinspires.ftc.teamcode.robot.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.robot.subsystems.Turret;

import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.ActiveOpMode;

/**
 * Робот целиком: все подсистемы + игровая логика (прицел турели, скорость шутера, подача мячей).
 *
 * Это NextFTC-подсистема, объединяющая все остальные: достаточно добавить в OpMode
 * {@code new SubsystemComponent(Robot.INSTANCE)} — и каждый цикл сначала считается логика
 * ({@link #periodic()} Robot), затем подсистемы отправляют команды на железо (их periodic()).
 * PedroComponent нужно добавлять раньше SubsystemComponent, чтобы поза была свежей.
 *
 * <pre>
 * Robot.INSTANCE.shoot();          // вызывать каждый цикл, пока зажата кнопка
 * Robot.INSTANCE.toggleShooter();
 * </pre>
 */
@Configurable
public class Robot implements Subsystem {
    @IgnoreConfigurable
    public static final Robot INSTANCE = new Robot();

    // ===== Настройки (Panels → Configurables) =====
    public static double intakePower = 1.0;
    public static double outtakePower = -0.4;
    /** Мощность интейка при подаче мячей в шутер. */
    public static double feedPower = 0.7;
    /** Пауза между открытием гейта и началом подачи, мс. */
    public static double gateOpenDelayMs = 300;
    /** Скорость шутера, когда не используется таблица по дистанции, тики/сек. */
    public static double fixedShooterVelocity = 1265;   // исходно 1340
    /** Скорость холостого хода шутера (когда шутер выключен, но не заглушен), тики/сек. */
    public static double idleShooterVelocity = 550;
    /** Ближе этого к цели турель замирает на последнем угле (вблизи угол скачет), дюймы. */
    public static double nearGoalRadius = 15;

    private final GoalSelector goalSelector = new GoalSelector();

    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private AimMode aimMode;
    private boolean shootOnMove, manualShooterVelocity;
    private boolean shooterEnabled, shooterKilled, feeding;
    /** Цель шутера уже пересчитана после включения (иначе atSpeed сравнит со старой целью холостого хода). */
    private boolean shooterTargetApplied;
    private double shooterVelocityOffset;

    private double distanceToGoal, predictedDistanceToGoal;
    private double heldTurretAngle;
    private double loopTimeMs;

    private Robot() {
    }

    /**
     * Сам Robot первым, за ним подсистемы: SubsystemComponent вызывает periodic() в этом порядке,
     * поэтому сначала считается логика, потом подсистемы отправляют команды на железо.
     */
    @Override
    public Set<Subsystem> getSubsystems() {
        Set<Subsystem> all = new LinkedHashSet<>();
        all.add(this);
        all.add(Drivetrain.INSTANCE);
        all.add(Intake.INSTANCE);
        all.add(Turret.INSTANCE);
        all.add(Shooter.INSTANCE);
        all.add(Gate.INSTANCE);
        all.add(PushArm.INSTANCE);
        return all;
    }

    @Override
    public void initialize() {
        resetState();
    }

    @Override
    public void periodic() {
        updateLogic();
    }

    /** Состояние сбрасывается при каждом init (объект живёт между OpMode'ами). */
    private void resetState() {
        goalSelector.reset();
        aimMode = AimMode.GOAL_CENTRIC;
        shootOnMove = true;
        manualShooterVelocity = false;
        shooterEnabled = false;
        shooterKilled = false;
        shooterTargetApplied = false;
        feeding = false;
        shooterVelocityOffset = 0;
        distanceToGoal = predictedDistanceToGoal = heldTurretAngle = loopTimeMs = 0;
        loopTimer.reset();
    }

    // ===================================================================
    //  Доступ к частям
    // ===================================================================

    public Follower follower() {
        return PedroComponent.follower();
    }

    public Drivetrain drivetrain() {
        return Drivetrain.INSTANCE;
    }

    public Intake intakeSubsystem() {
        return Intake.INSTANCE;
    }

    public Shooter shooter() {
        return Shooter.INSTANCE;
    }

    public Turret turret() {
        return Turret.INSTANCE;
    }

    public Gate gate() {
        return Gate.INSTANCE;
    }

    public PushArm pushArm() {
        return PushArm.INSTANCE;
    }

    public GoalSelector goalSelector() {
        return goalSelector;
    }

    // ===================================================================
    //  Интейк и стрельба
    // ===================================================================

    public void intake() {
        Intake.INSTANCE.setPower(intakePower);
    }

    public void outtake() {
        Intake.INSTANCE.setPower(outtakePower);
    }

    /** Остановить интейк и закрыть гейт. */
    public void stopIntake() {
        Intake.INSTANCE.stop();
        stopShooting();
    }

    /**
     * Стрелять — вызывать каждый цикл, пока зажата кнопка.
     * Открывает гейт, через gateOpenDelayMs начинает подавать мячи. Если шутер выключен — ничего не делает.
     */
    public void shoot() {
        if (!shooterEnabled) {
            if (feeding) {
                Intake.INSTANCE.stop();
                stopShooting();
            }
            return;
        }

        if (!feeding) {
            Intake.INSTANCE.stop();
            Gate.INSTANCE.open();
            feedTimer.reset();
            feeding = true;
        } else if (feedTimer.milliseconds() >= gateOpenDelayMs) {
            Intake.INSTANCE.setPower(feedPower);
        }
    }

    /** Закончить подачу: закрыть гейт. */
    public void stopShooting() {
        feeding = false;
        Gate.INSTANCE.close();
    }

    // ===================================================================
    //  Шутер
    // ===================================================================

    public void setShooterEnabled(boolean enabled) {
        if (enabled && !shooterEnabled) shooterTargetApplied = false;
        shooterEnabled = enabled;
        if (enabled) shooterKilled = false;
    }

    public void toggleShooter() {
        setShooterEnabled(!shooterEnabled);
    }

    /** Выключить шутер полностью (без холостого хода). */
    public void killShooter() {
        shooterEnabled = false;
        shooterKilled = true;
    }

    public boolean isShooterEnabled() {
        return shooterEnabled;
    }

    /** Шутер включён, его цель уже пересчитана и скорость в допуске. */
    public boolean isShooterAtSpeed() {
        return shooterEnabled && shooterTargetApplied && Shooter.INSTANCE.atTarget();
    }

    /** Добавка к скорости шутера (поверх таблицы или fixedShooterVelocity), тики/сек. */
    public void setShooterVelocityOffset(double offset) {
        shooterVelocityOffset = offset;
    }

    public void setFixedShooterVelocity(double velocity) {
        fixedShooterVelocity = velocity;
    }

    /** Ручная скорость: шутер всегда крутится на fixedShooterVelocity, таблица не используется. */
    public void toggleManualShooterVelocity() {
        manualShooterVelocity = !manualShooterVelocity;
    }

    /** Таблица по дистанции используется только в GOAL_CENTRIC и не в ручном режиме. */
    private boolean usesDistanceLut() {
        return !manualShooterVelocity && aimMode == AimMode.GOAL_CENTRIC;
    }

    // ===================================================================
    //  Прицел
    // ===================================================================

    public void setAimMode(AimMode mode) {
        aimMode = mode;
    }

    /** GOAL_CENTRIC ↔ FIELD_CENTRIC (из ROBOT_CENTRIC — в GOAL_CENTRIC). */
    public void toggleAimMode() {
        setAimMode(aimMode == AimMode.GOAL_CENTRIC ? AimMode.FIELD_CENTRIC : AimMode.GOAL_CENTRIC);
    }

    public AimMode getAimMode() {
        return aimMode;
    }

    /** Стрельба на ходу: упреждение по скорости робота. */
    public void toggleShootOnMove() {
        shootOnMove = !shootOnMove;
    }

    /** Сменить цель вручную (в GOAL_CENTRIC сторона всё равно выбирается по Y робота). */
    public void toggleGoalSide() {
        goalSelector.toggleSide();
    }

    public void toggleFarGoal() {
        goalSelector.toggleFar();
    }

    public double getDistanceToGoal() {
        return distanceToGoal;
    }

    // ===================================================================
    //  Пушбэк
    // ===================================================================

    public void togglePushArm() {
        PushArm.INSTANCE.toggle();
    }

    public void pushArmUp() {
        PushArm.INSTANCE.moveUp();
    }

    public void pushArmDown() {
        PushArm.INSTANCE.moveDown();
    }

    // ===================================================================
    //  Поза
    // ===================================================================

    public void resetPoseRight() {
        Drivetrain.INSTANCE.setPose(FieldPoses.RIGHT_RESET_POSE);
    }

    public void resetPoseLeft() {
        Drivetrain.INSTANCE.setPose(FieldPoses.LEFT_RESET_POSE);
    }

    // ===================================================================
    //  Цикл
    // ===================================================================

    /** Раз за цикл (до подсистем): прицел и скорость шутера. Одометрию уже обновил PedroComponent. */
    private void updateLogic() {
        loopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();

        // В init механизмы стоят: шутер не крутится, турель не двигается
        if (ActiveOpMode.opModeInInit()) return;

        Follower follower = follower();
        double turretAngle = calculateTurretAngle();
        Pose goal = goalSelector.goal();

        distanceToGoal = AimMath.distance(follower, goal);
        predictedDistanceToGoal = AimMath.predictedDistance(follower, goal);

        // Вблизи цели угол сильно скачет — держим последний
        if (aimMode == AimMode.GOAL_CENTRIC) {
            if (distanceToGoal < nearGoalRadius) turretAngle = heldTurretAngle;
            else heldTurretAngle = turretAngle;
        }

        if (shooterEnabled) {
            double velocity = usesDistanceLut()
                    ? Shooter.velocityForDistance(shootOnMove ? predictedDistanceToGoal : distanceToGoal)
                    : fixedShooterVelocity;
            Shooter.INSTANCE.setTargetVelocity(velocity + shooterVelocityOffset);
            shooterTargetApplied = true;
        } else {
            Shooter.INSTANCE.setIdleVelocity(shooterKilled ? 0 : idleShooterVelocity);
        }

        Turret.INSTANCE.setTargetAngle(turretAngle);
        Turret.INSTANCE.setFrozen(!shooterEnabled);   // турель двигается только при включённом шутере
    }

    private double calculateTurretAngle() {
        Follower follower = follower();
        switch (aimMode) {
            case GOAL_CENTRIC:
                goalSelector.selectSideByY(follower.getPose());
                return AimMath.turretAngleToGoal(follower, goalSelector.goal(), shootOnMove);
            case FIELD_CENTRIC:
                return AimMath.fieldCentricTurretAngle(follower, goalSelector.isRightSide());
            default:
                return 0;
        }
    }

    public void addTelemetry(Telemetry telemetry) {
        Follower follower = follower();
        Pose goal = goalSelector.goal();
        Pose predicted = AimMath.predictPose(follower, goal);

        telemetry.addLine("Bismillah");
        Drivetrain.INSTANCE.addTelemetry(telemetry);
        telemetry.addData("loop time ms", loopTimeMs);
        telemetry.addData("loop Hz", loopTimeMs > 0 ? 1000 / loopTimeMs : 0);
        telemetry.addData("aim mode", aimMode);
        telemetry.addData("shooter enabled", shooterEnabled);
        telemetry.addData("distance to goal", distanceToGoal);
        telemetry.addData("dx to goal (predicted)", goal.getX() - predicted.getX());
        telemetry.addData("dy to goal (predicted)", goal.getY() - predicted.getY());
        Shooter.INSTANCE.addTelemetry(telemetry);
        Turret.INSTANCE.addTelemetry(telemetry);
    }

}

