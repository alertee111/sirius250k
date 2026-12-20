package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.util.hardware.CachingServo;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.ftc.ActiveOpMode;

/** Пушбэк на одном серво. Стартует опущенным (downDegrees), по команде поднимается на upDegrees. */
@Configurable
public class PushArm implements Subsystem {
    @IgnoreConfigurable
    public static final PushArm INSTANCE = new PushArm();

    /** Опущен (старт), градусы серво. */
    public static double downDegrees = 0;
    /** Поднят, градусы серво. */
    public static double upDegrees = 250;
    /** Ход серво на полный ход 0→1 при PWM 500–2500 мкс, градусы (Axon). */
    public static double servoRangeDegrees = 355;

    private CachingServo servo;
    private boolean up = false;
    /** Ручная позиция из теста; NaN — не используется. */
    private double manualPosition = Double.NaN;

    private PushArm() {
    }

    @Override
    public void initialize() {
        servo = new CachingServo(ActiveOpMode.hardwareMap(), HardwareNames.PUSH_ARM_SERVO);
        servo.setDirection(Servo.Direction.FORWARD);
        servo.setPwmRange(500, 2500);
        up = false;
        manualPosition = Double.NaN;
        periodic();   // сразу опустить
    }

    public void moveUp() {
        setUp(true);
    }

    public void moveDown() {
        setUp(false);
    }

    public void toggle() {
        setUp(!up);
    }

    public void setUp(boolean up) {
        this.up = up;
        manualPosition = Double.NaN;
    }

    public boolean isUp() {
        return up;
    }

    /** Произвольная позиция серво 0..1 (для подбора позиций в тесте). */
    public void setPosition(double position) {
        manualPosition = position;
    }

    private static double degreesToPosition(double degrees) {
        return Math.max(0, Math.min(1, degrees / servoRangeDegrees));
    }

    // ===== Команды =====

    public Command upCommand() {
        return instant(this::moveUp).named("PushArmUp");
    }

    public Command downCommand() {
        return instant(this::moveDown).named("PushArmDown");
    }

    @Override
    public void periodic() {
        double position = !Double.isNaN(manualPosition)
                ? manualPosition
                : degreesToPosition(up ? upDegrees : downDegrees);
        servo.setPosition(position);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("push arm up", up);
    }
}
