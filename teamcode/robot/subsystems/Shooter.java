package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.util.control.BangBangPsvController;
import org.firstinspires.ftc.teamcode.robot.util.hardware.CachingVoltageSensor;
import org.firstinspires.ftc.teamcode.robot.util.math.LinearLut;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.ftc.ActiveOpMode;

/**
 * Шутер на двух моторах. Все скорости — в тиках/сек.
 *
 * По умолчанию скорость держит программный регулятор (useHubPid = false):
 * одна общая мощность на оба мотора по средней скорости, с компенсацией напряжения батареи
 * и разгоном на полной мощности, пока скорость сильно ниже цели (быстро восстанавливается после мяча).
 * Моторы стоят на разных хабах, поэтому два встроенных PID хабов тянули маховик каждый по-своему.
 *
 * useHubPid = true — старый режим: встроенный velocity-PIDF хаба (kP/kI/kD/kF).
 */
@Configurable
public class Shooter implements Subsystem {
    @IgnoreConfigurable
    public static final Shooter INSTANCE = new Shooter();

    /** false — программный регулятор (ниже), true — встроенный PIDF хабов. */
    public static boolean useHubPid = false;

    // --- Программный регулятор ---
    // Подобрано ShooterAutoTune 2026-12-18: FF R²=0.9963; kP 0.005 — выход 64 мс, перерег 30, ошибка -6
    // (до этого 2026-12-17: swS 0.0142, swV 0.000452; ещё раньше swP 0.003, swS 0.05, swV 0.00042)
    /** Мощность на 1 тик/с ошибки. */
    public static double swP = 0.005;
    /** Мощность на преодоление трения. */
    public static double swS = 0.0283;
    /** Мощность на 1 тик/с целевой скорости (при 12 В). */
    public static double swV = 0.000419;
    /** Интегральная часть: убирает постоянную ошибку скорости. Мощность на (тик/с · с). 0 = выкл. */
    public static double swI = 0.001;
    /** I копится только при |ошибке| меньше этого — во время просадки от мяча не накапливается. */
    public static double swIZone = 50;
    /** Предел вклада I в мощность. */
    public static double swIMax = 0.03;
    /** Если скорость ниже цели больше чем на столько — полная мощность. */
    public static double bangBangThreshold = 150;
    /** Выход из полной мощности при ошибке threshold × это (гистерезис). */
    public static double bangBangHysteresis = 0.5;
    /** Фильтр скорости, 1 = без фильтра. */
    public static double velocityAlpha = 1.0;

    // --- Встроенный PIDF хаба (только при useHubPid = true) ---
    public static double kP = 90, kI = 0, kD = 0, kF = 14.7;

    /** Допуск, при котором считаем, что шутер вышел на скорость. */
    public static double atTargetTolerance = 40;
    /** Пределы скорости, которую выдаёт таблица по дистанции. */
    public static double minLutVelocity = 1250, maxLutVelocity = 1800;   // было 1160 / 1420 — резало бы новую формулу

    /**
     * АВТОРПМ ФОРМУЛОЙ (useFormula = true): v = fA + fB·d + fC·d², d — дюймы, v — тики/с.
     * Подобрано по ShooterLutTuner 2026-12-18 (7 точек 43…79", R² = 0.987, отклонение ≤ ±19):
     *   43.0→1380  46.1→1430  50.5→1490  57.0→1530  63.8→1570  67.7→1590  79.0→1650
     * Вне снятого диапазона [fMinDist, fMaxDist] — прямая с наклоном fSlopeNear / fSlopeFar (тики/с на дюйм),
     * т.к. парабола после ~89" пошла бы вниз.
     */
    public static boolean useFormula = false;   // false — ровно по снятым точкам (таблица ниже), как в ShooterLutTuner
    public static double fA = 676.11, fB = 21.9337, fC = -0.122506;
    public static double fMinDist = 43, fMaxDist = 79;
    public static double fSlopeNear = 15, fSlopeFar = 5;

    /**
     * Скорость в зависимости от дистанции до цели (дюймы → тики/сек). Для другого шутера снять заново.
     * Снято ShooterLutTuner 2026-12-18 — между точками по прямой, ровно как попадало при съёмке.
     * (Старая таблица: 33→1110, 40→1150, 45→1180, 50→1220, 60→1230, 65→1260, 70→1290, 75→1320.)
     */
    private static final LinearLut VELOCITY_BY_DISTANCE = LinearLut.builder()
            .add(43.0, 1380)
            .add(46.1, 1430)
            .add(50.5, 1490)
            .add(57.0, 1530)
            .add(63.8, 1570)
            .add(67.7, 1590)
            .add(79.0, 1650)
            .allowExtrapolation(true)
            .build();

    private DcMotorEx motor1, motor2;
    private CachingVoltageSensor voltageSensor;
    private final BangBangPsvController controller = new BangBangPsvController(0, 0, 0, 0, 1, 1);

    private double targetVelocity = 0, currentVelocity = 0, power = 0;
    private boolean idle;

    // Что реально отправлено в моторы — чтобы не слать лишние команды
    private double appliedP, appliedI, appliedD, appliedF;
    private double appliedVelocity;
    private boolean coasting;
    private Boolean appliedHubMode;

    private Shooter() {
    }

    @Override
    public void initialize() {
        HardwareMap hardwareMap = ActiveOpMode.hardwareMap();
        motor1 = hardwareMap.get(DcMotorEx.class, HardwareNames.SHOOTER_MOTOR_1);
        motor2 = hardwareMap.get(DcMotorEx.class, HardwareNames.SHOOTER_MOTOR_2);
        voltageSensor = new CachingVoltageSensor(hardwareMap);

        // Моторы стоят зеркально
        motor1.setDirection(DcMotorSimple.Direction.REVERSE);
        motor2.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotorEx motor : new DcMotorEx[]{motor1, motor2}) {
            motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }

        // Объект живёт между OpMode'ами — сбрасываем состояние
        targetVelocity = 0;
        currentVelocity = 0;
        power = 0;
        idle = false;
        controller.reset();
        appliedHubMode = null;
        applyModeIfChanged();
    }

    /** Скорость для выстрела с данной дистанции (по таблице, с ограничением min/max). */
    public static double velocityForDistance(double distance) {
        double v = useFormula ? formulaVelocity(distance) : VELOCITY_BY_DISTANCE.get(distance);
        return Range.clip(v, minLutVelocity, maxLutVelocity);
    }

    /** Парабола в снятом диапазоне, за ним — прямая. */
    public static double formulaVelocity(double d) {
        if (d < fMinDist) return quad(fMinDist) + fSlopeNear * (d - fMinDist);
        if (d > fMaxDist) return quad(fMaxDist) + fSlopeFar * (d - fMaxDist);
        return quad(d);
    }

    private static double quad(double d) {
        return fA + fB * d + fC * d * d;
    }

    /** Держать скорость (разгоняет и тормозит). */
    public void setTargetVelocity(double velocity) {
        idle = false;
        targetVelocity = velocity;
    }

    /** Холостой ход: разгоняет до velocity, но если крутится быстрее — не тормозит, даёт выбегать. */
    public void setIdleVelocity(double velocity) {
        idle = true;
        targetVelocity = velocity;
    }

    public void stop() {
        setTargetVelocity(0);
    }

    public boolean atTarget() {
        return Math.abs(targetVelocity - currentVelocity) <= atTargetTolerance;
    }

    public double getVelocity() {
        return currentVelocity;
    }

    /** Мощность программного регулятора (0..1). */
    public double getPower() {
        return power;
    }

    public double getTargetVelocity() {
        return targetVelocity;
    }

    // ===== Команды =====

    /** Задать скорость и дождаться выхода на неё. */
    public Command spinUpTo(double velocity) {
        return instant(() -> setTargetVelocity(velocity))
                .then(new WaitUntil(this::atTarget))
                .named("ShooterSpinUp(" + velocity + ")");
    }

    @Override
    public void periodic() {
        applyModeIfChanged();

        currentVelocity = (motor1.getVelocity() + motor2.getVelocity()) / 2.0;
        boolean shouldCoast = targetVelocity == 0 || (idle && currentVelocity > targetVelocity);

        if (useHubPid) {
            applyPidfIfChanged();
            if (shouldCoast) {
                if (!coasting) {
                    motor1.setPower(0);
                    motor2.setPower(0);
                    coasting = true;
                    appliedVelocity = Double.NaN;
                }
            } else if (coasting || targetVelocity != appliedVelocity) {
                motor1.setVelocity(targetVelocity);
                motor2.setVelocity(targetVelocity);
                appliedVelocity = targetVelocity;
                coasting = false;
            }
            return;
        }

        // Программный регулятор: одна мощность на оба мотора
        controller.setCoefficients(swP, swS, swV, bangBangThreshold, bangBangHysteresis, velocityAlpha);
        controller.setIntegral(swI, swIZone, swIMax);
        double output = controller.calculate(currentVelocity, targetVelocity, voltageSensor.getVoltage());
        // Маховик не тормозим мотором назад — только выбегом
        power = shouldCoast ? 0 : Range.clip(output, 0, 1);
        motor1.setPower(power);
        motor2.setPower(power);
    }

    /** Переключает режим моторов: для программного регулятора хаб не должен сам держать скорость. */
    private void applyModeIfChanged() {
        if (appliedHubMode != null && appliedHubMode == useHubPid) return;
        DcMotor.RunMode mode = useHubPid ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER;
        motor1.setMode(mode);
        motor2.setMode(mode);
        appliedHubMode = useHubPid;
        // Сбросить кэш, чтобы после переключения команды ушли заново
        appliedP = appliedI = appliedD = appliedF = Double.NaN;
        appliedVelocity = Double.NaN;
        coasting = false;
    }

    private void applyPidfIfChanged() {
        if (kP == appliedP && kI == appliedI && kD == appliedD && kF == appliedF) return;
        motor1.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        motor2.setVelocityPIDFCoefficients(kP, kI, kD, kF);
        appliedP = kP;
        appliedI = kI;
        appliedD = kD;
        appliedF = kF;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("----- SHOOTER -----");
        telemetry.addData("shooter at target", atTarget());
        telemetry.addData("shooter velocity (avg)", currentVelocity);
        telemetry.addData("shooter motor1 / motor2", motor1.getVelocity() + " / " + motor2.getVelocity());
        telemetry.addData("shooter target", targetVelocity);
        telemetry.addData("shooter idle", idle);
        telemetry.addData("shooter mode", useHubPid ? "hub PIDF" : "software " + controller.getState());
        telemetry.addData("shooter power", power);
        telemetry.addData("shooter I power", controller.getIntegralPower());
    }

    /** Вклад I в мощность — для телеметрии. */
    public double getIntegralPower() {
        return controller.getIntegralPower();
    }

    /** Напряжение батареи, В (для телеметрии). */
    public double getVoltage() {
        return voltageSensor == null ? 0 : voltageSensor.getVoltage();
    }
}
