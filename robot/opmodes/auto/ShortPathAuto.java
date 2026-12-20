package org.firstinspires.ftc.teamcode.robot.opmodes.auto;

import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.robot.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.robot.commands.Follow;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.groups.SequentialGroup;

/**
 * Автономка по пути из Pedro Visualizer: start (10.059, 125.61) → (10.149, 112.25), угол 0°.
 */
@Autonomous(name = "ShortPathAuto", group = "!0Auto")
public class ShortPathAuto extends RobotAutoBase {

    // ===== Точки (из визуализатора, без изменений) =====
    private final Pose start = FieldPoses.deg(10.059, 125.6097, 0);
    private final Pose path1 = FieldPoses.deg(10.149, 112.2504, 0);

    @Override
    protected Pose startPose() {
        return start;
    }

    @Override
    protected Command routine() {
        return new SequentialGroup(
                new Follow(path1()),
                stopOpMode()
        );
    }

    public PathChain path1() {
        return line(start, path1);
    }
}
