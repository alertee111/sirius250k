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

/** Гейт перед шутером: закрыт — мячи не проходят, открыт — подаются в шутер. Стартует закрытым. */
@Configurable
public class Gate implements Subsystem {
    @IgnoreConfigurable
    public static final Gate INSTANCE = new Gate();

    // Настройки стоппера из robot_backup (направление серво — REVERSE)
    public static double closedPosition = 0.35;
    public static double openPosition = 0.65;

    private CachingServo servo;
    private boolean open = false;
    /** Ручная позиция из теста; NaN — не используется. */
    private double manualPosition = Double.NaN;

    private Gate() {
    }

    @Override
    public void initialize() {
        servo = new CachingServo(ActiveOpMode.hardwareMap(), HardwareNames.GATE_SERVO);
        servo.setDirection(Servo.Direction.REVERSE);
        open = false;
        manualPosition = Double.NaN;
        periodic();   // сразу выставить закрытое положение
    }

    public void open() {
        setOpen(true);
    }

    public void close() {
        setOpen(false);
    }

    public void setOpen(boolean open) {
        this.open = open;
        manualPosition = Double.NaN;
    }

    public boolean isOpen() {
        return open;
    }

    /** Произвольная позиция серво (для подбора позиций в тесте). */
    public void setPosition(double position) {
        manualPosition = position;
    }

    // ===== Команды =====

    public Command openCommand() {
        return instant(this::open).named("GateOpen");
    }

    public Command closeCommand() {
        return instant(this::close).named("GateClose");
    }

    @Override
    public void periodic() {
        if (!Double.isNaN(manualPosition)) servo.setPosition(manualPosition);
        else servo.setPosition(open ? openPosition : closedPosition);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("gate open", open);
    }
}
