package org.firstinspires.ftc.teamcode.robot.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.robot.commands.Follow;
import org.firstinspires.ftc.teamcode.robot.commands.RobotCommands;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;

/**
 * Стоим на старте (58, 8, 90°) и стреляем:
 *   1) шутер вкл, ждём скорость
 *   2) открываем гейт
 *   3) пауза gateDelayMs, пока гейт откроется
 *   4) интейк + трансфер подают мячи shootMs
 *   5) стоп интейк/трансфер, гейт закрыт, шутер выкл
 * Затем едем по кривой в (7.0967, 100.3875, 90°).
 * Конечная поза = стартовая поза SoloAdil (AdilTeleOp.startX/startY/startHeadingDeg).
 */
@Configurable
@Autonomous(name = "ShootThenPathAuto", group = "!0Auto")
public class ShootThenPathAuto extends RobotAutoBase {

    /** Пауза между открытием гейта и включением интейка/трансфера, мс. */
    public static double gateDelayMs = 300;
    /** Сколько подавать мячи (интейк + трансфер), мс. */
    public static double shootMs = 10_000;
    /** Добавка к скорости шутера на время стрельбы, тики/сек. */
    public static double shooterVelocityBoost = 230;

    // ===== Точки (из визуализатора) =====
    private final Pose start = FieldPoses.deg(58, 8, 90);
    private final Pose path1 = FieldPoses.deg(7.0967, 100.3875, 90);
    private final Pose path1Control1 = FieldPoses.deg(18.1173, 48.3841, 0);

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command routine() {
        return new SequentialGroup(
                shootPreload(),
                new Follow(path1()),
                stopOpMode()
        );
    }

    /** Гейт → интейк + трансфер → стоп. */
    private Command shootPreload() {
        return new SequentialGroup(
                RobotCommands.setShooterVelocityOffset(shooterVelocityBoost),
                RobotCommands.setShooterEnabled(true),
                RobotCommands.waitForShooter(),                                 // 1) шутер на скорости
                new InstantCommand("GateOpen", () -> robot.gate().open()),     // 2) открыть гейт
                new Delay(gateDelayMs / 1000.0),                                // 3) гейт успел открыться
                RobotCommands.intake(),                                         // 4) интейк + трансфер на полную
                new Delay(shootMs / 1000.0),
                RobotCommands.stopIntake(),                                     // 5) стоп моторов + гейт закрыт
                RobotCommands.setShooterEnabled(false),
                RobotCommands.setShooterVelocityOffset(0)
        );
    }

    // ===== Пути (из визуализатора) =====

    public PathChain path1() {
        return curve(start, path1Control1, path1);
    }
}
