package org.firstinspires.ftc.teamcode.robot.opmodes.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.commands.Follow;
import org.firstinspires.ftc.teamcode.robot.commands.RobotCommands;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.groups.SequentialGroup;

/**
 * Автономка по путям из Pedro Visualizer (path1..path16), точки и пути — как в визуализаторе.
 *
 * Сценарий:
 *  1. path1 → стоим 1 с → стреляем 1 с → шутер выкл.
 *  2. path2, path3 → интейк вкл → path4 … path16 → интейк выкл.
 */
@Configurable
@Autonomous(name = "VisualizerAuto", group = "!0Auto")
public class VisualizerAuto extends RobotAutoBase {

    // ===== Тайминги, мс — подбирать на поле (Panels) =====
    /** Сколько стоим после path1 перед стрельбой. */
    public static long waitAfterPath1Ms = 1000;
    /** Сколько стреляем после path1. */
    public static double shootMs = 1000;

    /**
     * Перед робота в коде (Pinpoint/Pedro) смотрит в другую сторону, чем в визуализаторе,
     * поэтому ко всем углам из визуализатора добавляется этот сдвиг. X/Y не меняются.
     * Если робот поедет наоборот — поставить 0.
     */
    public static double headingOffsetDeg = 0;

    /** Как FieldPoses.deg(), но с поворотом угла на headingOffsetDeg. */
    private static Pose p(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg + headingOffsetDeg));
    }

    // Точки создаются в routine(), чтобы headingOffsetDeg из Panels применялся без перезапуска
    private Pose startPoint() {
        return p(59, 8, 90);
    }

    @Override
    protected Pose startPose() {
        return startPoint();
    }

    @Override
    protected Command routine() {
        Pose start = startPoint();
        Pose point1 = p(59, 12, 90);
        Pose point2 = p(59, 12, 180);
        Pose point3Start = p(59, 12, 180);
        Pose point3 = p(59, 7.7, 180);
        Pose point4Start = p(59, 7.7, 180);
        Pose point4 = p(7.875, 7.7, 180);
        Pose point5Start = p(7.875, 7.7, 180);
        Pose point5 = p(18, 30, 180);
        Pose point6Start = p(18, 30, 180);
        Pose point6 = p(59, 128, -90);
        Pose point6Control1 = p(14, 100, 0);
        Pose point7Start = p(59, 128, -90);
        Pose point7 = p(46.75, 120, 90);
        Pose point8Start = p(46.75, 120, 90);
        Pose point8 = p(46.75, 129.82, 90);
        Pose point9Start = p(46.75, 129.82, 90);
        Pose point9 = p(46.75, 120, 90);
        Pose point10Start = p(46.75, 120, 90);
        Pose point10 = p(59, 128, -90);
        Pose point11Start = p(59, 128, -90);
        Pose point11 = p(20, 47, 180);
        Pose point11Control1 = p(20, 100, 0);
        Pose point12Start = p(20, 47, 180);
        Pose point12 = p(11.8, 47, 180);
        Pose point13Start = p(11.8, 47, 180);
        Pose point13 = p(20, 47, 180);
        Pose point14Start = p(20, 47, 180);
        Pose point14 = p(59, 12, 90);
        Pose point15Start = p(59, 12, 90);
        Pose point15 = p(22, 94, 0);
        Pose point15Control1 = p(22, 50, 0);
        Pose point16 = p(7.9, 94, 0);

        // В визуализаторе path16 — reverseTangent (робот едет задом). Если перед робота развёрнут
        // на 180° (headingOffsetDeg = 180), чтобы робот стоял так же, как в визуализаторе, — tangent.
        PathChain path16 = lineTangent(point15, point16, headingOffsetDeg != 180);

        return new SequentialGroup(
                // --- path1 → стоим секунду → стреляем секунду → шутер выкл ---
                RobotCommands.setShooterEnabled(true),   // разгоняется, пока едем path1
                new Follow(line(start, point1)),
                new Delay(waitAfterPath1Ms / 1000.0),
                RobotCommands.shoot(shootMs),
                RobotCommands.setShooterEnabled(false),

                new Follow(lineConstant(point1, point2, point2.getHeading())),
                new Follow(line(point3Start, point3)),
                RobotCommands.intake(),                  // между path3 и path4 — интейк вкл
                new Follow(line(point4Start, point4)),
                new Follow(line(point5Start, point5)),
                new Follow(curve(point6Start, point6Control1, point6)),
                new Follow(line(point7Start, point7)),
                new Follow(line(point8Start, point8)),
                new Follow(line(point9Start, point9)),
                new Follow(line(point10Start, point10)),
                new Follow(curve(point11Start, point11Control1, point11)),
                new Follow(line(point12Start, point12)),
                new Follow(line(point13Start, point13)),
                new Follow(line(point14Start, point14)),
                new Follow(curve(point15Start, point15Control1, point15)),
                new Follow(path16),
                RobotCommands.stopIntake(),              // в конце — интейк выкл
                stopOpMode()
        );
    }
}
