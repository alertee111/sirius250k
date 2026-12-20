package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.robot.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.util.hardware.CachingServo;

import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.ftc.ActiveOpMode;

/**
 * Турель на двух серво. Угол в градусах относительно робота (0 = вперёд).
 * Скорость поворота ограничена maxSlewDegPerSec.
 * Пока {@link #setFrozen(boolean) заморожена} — серво не получают новых команд. После initialize() — заморожена.
 */
@Configurable
public class Turret implements Subsystem {
    @IgnoreConfigurable
    public static final Turret INSTANCE = new Turret();

    /** Ход Axon на полный ход серво 0→1 при PWM 500–2500 мкс, градусы. */
    public static double servoRangeDegrees = 343;   // подобрано TurretCalibration 2026-12-18 (было 355)
    /** Редукция: servoTurns оборотов Axon = turretTurns оборотов турели. */
    public static double servoTurns = 45;
    public static double turretTurns = 104;
    /** Позиция серво при угле турели 0°. */
    public static double centerServoPosition = 0.498;   // подобрано TurretCalibration 2026-12-18 (было 0.5)
    /** true: рост угла турели уменьшает позицию серво. */
    public static boolean inverted = false;
    /** true, если второе серво стоит зеркально к первому. */
    public static boolean mirrorSecondServo = false;
    /** Программный предел поворота в каждую сторону, градусы. */
    public static double limitDegrees = 160;
    /** Макс. скорость поворота команды, град/с. 0 = без ограничения. */
    public static double maxSlewDegPerSec = 800;
    /** Сколько ждать после окончания поворота, пока серво дотянут, мс. */
    public static double settleMs = 80;

    private CachingServo servo1, servo2;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();

    private double targetAngle = 0;     // куда нужно
    private double commandedAngle = 0;  // куда командуем сейчас (плавно догоняет targetAngle)
    private double servoPosition = 0.5;
    private boolean firstUpdate = true, slewing = false, frozen = false;

    private Turret() {
    }

    /** Градусов турели на полный ход серво 0→1. */
    private static double degreesPerServoRange() {
        return servoRangeDegrees * turretTurns / servoTurns;
    }

    @Override
    public void initialize() {
        HardwareMap hardwareMap = ActiveOpMode.hardwareMap();
        servo1 = createServo(hardwareMap, HardwareNames.TURRET_SERVO_1);
        servo2 = createServo(hardwareMap, HardwareNames.TURRET_SERVO_2);
        targetAngle = 0;
        commandedAngle = 0;
        servoPosition = 0.5;
        firstUpdate = true;
        slewing = false;
        frozen = true;   // в init турель не двигается; OpMode/Robot размораживает после старта
    }

    private static CachingServo createServo(HardwareMap hardwareMap, String name) {
        CachingServo servo = new CachingServo(hardwareMap, name);
        servo.setPwmRange(500, 2500);
        servo.setThreshold(0.0003);
        return servo;
    }

    /** Куда повернуть турель, градусы. Если цель за пределом — встаём в ближайший упор. */
    public void setTargetAngle(double degrees) {
        double angle = AngleUnit.normalizeDegrees(degrees);

        if (Math.abs(angle) > limitDegrees)
            angle = commandedAngle >= 0 ? limitDegrees : -limitDegrees;

        targetAngle = Range.clip(angle, -limitDegrees, limitDegrees);
    }

    /** true — серво не двигаются (в Robot: турель двигается только при включённом шутере). */
    public void setFrozen(boolean frozen) {
        this.frozen = frozen;
    }

    public double getTargetAngle() {
        return targetAngle;
    }

    /** Угол, который сейчас реально командуется серво (с учётом ограничения скорости). */
    public double getCommandedAngle() {
        return commandedAngle;
    }

    /** Позиция, которая сейчас подаётся на turret1 (0..1). */
    public double getServoPosition() {
        return servoPosition;
    }

    /** Поворот закончен и серво успели дотянуть. */
    public boolean isSettled() {
        return !slewing && settleTimer.milliseconds() > settleMs;
    }

    private double angleToServoPosition(double angle) {
        double delta = angle / degreesPerServoRange();
        return Range.clip(inverted ? centerServoPosition - delta : centerServoPosition + delta, 0, 1);
    }

    @Override
    public void periodic() {
        // dt ограничен: после паузы (init → start, заморозка) не будет одного гигантского шага
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        if (frozen) return;

        if (firstUpdate) {
            commandedAngle = targetAngle;
            firstUpdate = false;
            settleTimer.reset();
        } else if (maxSlewDegPerSec > 0) {
            double maxStep = maxSlewDegPerSec * dt;
            commandedAngle += Range.clip(targetAngle - commandedAngle, -maxStep, maxStep);
        } else {
            commandedAngle = targetAngle;
        }

        boolean nowSlewing = Math.abs(targetAngle - commandedAngle) > 0.5;
        if (slewing && !nowSlewing) settleTimer.reset();   // поворот закончен — ждём дотягивания
        slewing = nowSlewing;

        servoPosition = angleToServoPosition(commandedAngle);
        servo1.setPosition(servoPosition);
        servo2.setPosition(mirrorSecondServo ? 1.0 - servoPosition : servoPosition);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("----- TURRET -----");
        telemetry.addData("turret target angle", targetAngle);
        telemetry.addData("turret commanded angle", commandedAngle);
        telemetry.addData("turret servo position", servoPosition);
        telemetry.addData("turret settled", isSettled());
    }
}
