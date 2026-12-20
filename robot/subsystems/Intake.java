package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.HardwareNames;
import org.firstinspires.ftc.teamcode.robot.util.hardware.CachingMotor;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.ftc.ActiveOpMode;

/**
 * Интейк из двух моторов: собственно интейк и транспортёр (подаёт в шутер). Управляются раздельно.
 * Методы только запоминают мощность, на моторы она уходит в {@link #periodic()}.
 */
public class Intake implements Subsystem {
    public static final Intake INSTANCE = new Intake();

    private CachingMotor intakeMotor, transferMotor;
    private double intakePower = 0, transferPower = 0;

    private Intake() {
    }

    @Override
    public void initialize() {
        HardwareMap hardwareMap = ActiveOpMode.hardwareMap();
        intakeMotor = new CachingMotor(hardwareMap, HardwareNames.INTAKE_MOTOR);
        transferMotor = new CachingMotor(hardwareMap, HardwareNames.TRANSFER_MOTOR);
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        stop();
    }

    /** Оба мотора с одной мощностью. Отрицательная — выплёвывать. */
    public void setPower(double power) {
        setPowers(power, power);
    }

    /** Крутится только интейк, транспортёр стоит. */
    public void setIntakeOnly(double power) {
        setPowers(power, 0);
    }

    public void setPowers(double intakePower, double transferPower) {
        this.intakePower = intakePower;
        this.transferPower = transferPower;
    }

    public void stop() {
        setPowers(0, 0);
    }

    // ===== Команды =====

    public Command powerCommand(double power) {
        return instant(() -> setPower(power)).named("Intake(" + power + ")");
    }

    public Command stopCommand() {
        return instant(this::stop).named("IntakeStop");
    }

    @Override
    public void periodic() {
        intakeMotor.setPower(intakePower);
        transferMotor.setPower(transferPower);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addLine("----- INTAKE -----");
        telemetry.addData("intake power", intakePower);
        telemetry.addData("transfer power", transferPower);
    }
}
