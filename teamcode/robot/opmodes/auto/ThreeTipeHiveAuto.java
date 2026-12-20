package org.firstinspires.ftc.teamcode.robot.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.commands.Follow;
import org.firstinspires.ftc.teamcode.robot.commands.RobotCommands;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.Commands;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.groups.ParallelRaceGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;

/**
 * Автономка "adilauto3" (3 хайва + 2 цветка + парковка в Loading Zone) на базе Pedro 2 + NextFTC.
 *
 * Сценарий (14 путей):
 *  1. path11: старт (59, 8, 90°) → (59, 12, 90°), стрельба прелоадом (Hive 1).
 *  2. path22: разворот и выход на нижний ряд (59, 7.7, 180°).
 *  3. path33–path44: интейк по нижнему ряду → (7.875, 7.7) → выход (18, 30, 180°).
 *  4. path55: дуга к левому хайву (59, 128, -90°), стрельба (Hive 2).
 *  5. path66–path88: подход к Flower 1 (46.75, 120, 90°), забор (46.75, 129.82), отход.
 *  6. path99: возврат к левому хайву (59, 128, -90°), стрельба (Hive 3).
 *  7. path1010–path1212: дуга к Flower 2 (20, 47, 180°), забор (11.8, 47), отход.
 *  8. path1313–path1414: дуга к Loading Zone (22, 94, 0°) и парковка задом (7.9, 94, 0°).
 */
@Configurable
@Autonomous(name = "adilauto3", group = "!0Auto")
public class ThreeTipeHiveAuto extends RobotAutoBase {

    // ===== Тайминги и параметры (правятся в Panels → Configurables) =====
    /** Время стрельбы прелоадом (Hive 1), мс. */
    public static double preloadShootMs = 1500;
    /** Время стрельбы на Hive 2 и Hive 3, мс. */
    public static double hiveShootMs = 1800;
    /** Макс. ожидание выхода шутера на скорость перед стрельбой, мс. */
    public static double spinUpTimeoutMs = 1500;
    /** Пауза на цветке (Flower 1 / Flower 2) для уверенного забора, мс. */
    public static double flowerPickDelayMs = 250;
    /** Макс. мощность базы при заборе (интейк-участки), 0..1. */
    public static double intakeMaxPower = 0.8;
    /** Добавка к скорости шутера в автономке, тики/сек. */
    public static double shooterVelocityOffset = 0;
    /** Сдвиг углов из визуализатора, градусы (0 или 180, если перед развёрнут). */
    public static double headingOffsetDeg = 0;

    private static Pose p(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg + headingOffsetDeg));
    }

    private Pose startPoint() {
        return p(59, 8, 90);
    }

    @Override
    protected Pose startPose() {
        return startPoint();
    }

    /** Дождаться выхода шутера на скорость (с таймаутом), отстреляться, остановить интейк и закрыть гейт. */
    private Command shootBurst(double durationMs) {
        return new SequentialGroup(
                RobotCommands.setShooterVelocityOffset(shooterVelocityOffset),
                RobotCommands.setShooterEnabled(true),
                new ParallelRaceGroup(
                        RobotCommands.waitForShooter(),
                        new Delay(spinUpTimeoutMs / 1000.0)
                ),
                Commands.run(() -> robot.shoot()).endAfter(durationMs / 1000.0),
                RobotCommands.stopIntake(),
                RobotCommands.setShooterEnabled(false),
                RobotCommands.setShooterVelocityOffset(0)
        ).named("ShootBurst(" + durationMs + "ms)");
    }

    @Override
    protected Command routine() {
        // ===== Точки из визуализатора =====
        Pose start = startPoint();
        Pose point11Hive1ShootPreload = p(59, 12, 90);
        Pose point22AlignBottomRowStart = p(59, 12, 90);
        Pose point22AlignBottomRow = p(59, 7.7, 180);
        Pose point33IntakeBottomRow = p(7.875, 7.7, 180);
        Pose point44ExitRow = p(18, 30, 180);
        Pose point55ToLeftHive2Start = p(18, 30, 180);
        Pose point55ToLeftHive2 = p(59, 128, -90);
        Pose point55ToLeftHive2Control1 = p(14, 100, 0);
        Pose point66ApproachFlower1Start = p(59, 128, -90);
        Pose point66ApproachFlower1 = p(46.75, 120, 90);
        Pose point77PickFlower1 = p(46.75, 129.82, 90);
        Pose point88ExitFlower1 = p(46.75, 120, 90);
        Pose point99ReturnLeftHive3Start = p(46.75, 120, 90);
        Pose point99ReturnLeftHive3 = p(59, 128, -90);
        Pose point1010ApproachFlower2Start = p(59, 128, -90);
        Pose point1010ApproachFlower2 = p(20, 47, 180);
        Pose point1010ApproachFlower2Control1 = p(20, 100, 0);
        Pose point1111PickFlower2 = p(11.8, 47, 180);
        Pose point1212ExitFlower2 = p(20, 47, 180);
        Pose point1313ApproachLoadingZoneStart = p(20, 47, 180);
        Pose point1313ApproachLoadingZone = p(22, 94, 0);
        Pose point1313ApproachLoadingZoneControl1 = p(22, 50, 0);
        Pose point1414ParkLoadingZone = p(7.9, 94, 0);

        // ===== Пути (Pedro 2) =====
        PathChain path11Hive1ShootPreload = lineConstant(start, point11Hive1ShootPreload, point11Hive1ShootPreload.getHeading());
        PathChain path22AlignBottomRow = line(point22AlignBottomRowStart, point22AlignBottomRow);
        PathChain path33IntakeBottomRow = lineConstant(point22AlignBottomRow, point33IntakeBottomRow, point33IntakeBottomRow.getHeading());
        PathChain path44ExitRow = lineConstant(point33IntakeBottomRow, point44ExitRow, point44ExitRow.getHeading());
        PathChain path55ToLeftHive2 = curve(point55ToLeftHive2Start, point55ToLeftHive2Control1, point55ToLeftHive2);
        PathChain path66ApproachFlower1 = line(point66ApproachFlower1Start, point66ApproachFlower1);
        PathChain path77PickFlower1 = lineConstant(point66ApproachFlower1, point77PickFlower1, point77PickFlower1.getHeading());
        PathChain path88ExitFlower1 = lineConstant(point77PickFlower1, point88ExitFlower1, point88ExitFlower1.getHeading());
        PathChain path99ReturnLeftHive3 = line(point99ReturnLeftHive3Start, point99ReturnLeftHive3);
        PathChain path1010ApproachFlower2 = curve(point1010ApproachFlower2Start, point1010ApproachFlower2Control1, point1010ApproachFlower2);
        PathChain path1111PickFlower2 = lineConstant(point1010ApproachFlower2, point1111PickFlower2, point1111PickFlower2.getHeading());
        PathChain path1212ExitFlower2 = lineConstant(point1111PickFlower2, point1212ExitFlower2, point1212ExitFlower2.getHeading());
        PathChain path1313ApproachLoadingZone = curve(point1313ApproachLoadingZoneStart, point1313ApproachLoadingZoneControl1, point1313ApproachLoadingZone);
        PathChain path1414ParkLoadingZone = lineTangent(point1313ApproachLoadingZone, point1414ParkLoadingZone, headingOffsetDeg != 180);

        return new SequentialGroup(
                // 1) Hive 1: разгоняем шутер по пути и стреляем прелоад
                RobotCommands.setShooterEnabled(true),
                new Follow(path11Hive1ShootPreload),
                shootBurst(preloadShootMs),

                // 2) Выход на нижний ряд и забор
                new Follow(path22AlignBottomRow),
                RobotCommands.intake(),
                new Follow(path33IntakeBottomRow, true, intakeMaxPower),
                new Follow(path44ExitRow),
                RobotCommands.stopIntake(),

                // 3) Дуга к левому хайву (разгон шутера по пути) → стрельба Hive 2
                RobotCommands.setShooterEnabled(true),
                new Follow(path55ToLeftHive2),
                shootBurst(hiveShootMs),

                // 4) Flower 1: подход, забор, отход
                new Follow(path66ApproachFlower1),
                RobotCommands.intake(),
                new Follow(path77PickFlower1, true, intakeMaxPower),
                new Delay(flowerPickDelayMs / 1000.0),
                new Follow(path88ExitFlower1),
                RobotCommands.stopIntake(),

                // 5) Возврат к левому хайву (разгон шутера по пути) → стрельба Hive 3
                RobotCommands.setShooterEnabled(true),
                new Follow(path99ReturnLeftHive3),
                shootBurst(hiveShootMs),

                // 6) Flower 2: подход, забор, отход
                new Follow(path1010ApproachFlower2),
                RobotCommands.intake(),
                new Follow(path1111PickFlower2, true, intakeMaxPower),
                new Delay(flowerPickDelayMs / 1000.0),
                new Follow(path1212ExitFlower2),
                RobotCommands.stopIntake(),

                // 7) Парковка в Loading Zone
                new Follow(path1313ApproachLoadingZone),
                new Follow(path1414ParkLoadingZone),
                new InstantCommand("KillShooter", () -> robot.killShooter()),
                stopOpMode()
        );
    }
}
