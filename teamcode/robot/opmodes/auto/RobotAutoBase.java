package org.firstinspires.ftc.teamcode.robot.opmodes.auto;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.PathChain;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.robot.Robot;
import org.firstinspires.ftc.teamcode.robot.aiming.FieldPoses;
import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsDrawing;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.core.components.SubsystemComponent;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.NextFTCOpMode;
import dev.nextftc.ftc.components.BulkReadComponent;

/**
 * Основа автономки на NextFTC + Pedro 2: компоненты, запуск сценария, телеметрия, сохранение позы.
 * Наследнику остаётся задать {@link #startPose()} и {@link #routine()}.
 *
 * Порядок за цикл: PedroComponent (follower.update) → Robot (логика) → подсистемы (железо) →
 * onUpdate (телеметрия) → команды (CommandManager) → bulk-кэш сброшен.
 */
public abstract class RobotAutoBase extends NextFTCOpMode {
    protected final Robot robot = Robot.INSTANCE;
    /** Panels: http://192.168.43.1:8001 */
    private final TelemetryManager panels = PanelsTelemetry.INSTANCE.getTelemetry();

    protected RobotAutoBase() {
        addComponents(
                new PedroComponent(Constants::createFollower),   // первым: поза свежая для Robot
                new SubsystemComponent(Robot.INSTANCE),          // Robot + все подсистемы
                BulkReadComponent.INSTANCE
        );
    }

    protected abstract Pose startPose();

    /** Сценарий автономки. Вызывается на старте, когда follower и подсистемы уже созданы. */
    protected abstract Command routine();

    protected Follower follower() {
        return PedroComponent.follower();
    }

    @Override
    public void onInit() {
        follower().setStartingPose(startPose());
    }

    @Override
    public void onWaitForStart() {
        telemetry.addLine("Ready");
        telemetry.addData("start", startPose());
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        routine().schedule();
    }

    @Override
    public void onUpdate() {
        addTelemetry();
        telemetry.update();
    }

    @Override
    public void onStop() {
        FieldPoses.teleOpStartPose = follower().getPose();
    }

    /** Телеметрия в Driver Hub + Panels, и робот с целью на вкладке Field в Panels. */
    protected void addTelemetry() {
        Pose pose = follower().getPose();
        Pose goal = robot.goalSelector().goal();

        data("distance to goal", robot.getDistanceToGoal());
        data("x", pose.getX());
        data("y", pose.getY());
        data("heading", Math.toDegrees(pose.getHeading()));
        data("shooter enabled", robot.isShooterEnabled());
        data("shooter at speed", robot.isShooterAtSpeed());
        data("goal", String.format("%.1f, %.1f", goal.getX(), goal.getY()));

        if (follower().isBusy()) {
            data("path distance remaining", follower().getTotalDistanceRemaining());
            data("path number", follower().getChainIndex());
        }
        panels.update();

        PanelsDrawing.point(goal, 3, "gold");
        PanelsDrawing.line(pose, goal, "rgba(255,215,0,0.4)", 0.5);
        PanelsDrawing.robot(pose, robot.isShooterEnabled() ? "white" : "gray");
        PanelsDrawing.update();
    }

    private void data(String key, Object value) {
        telemetry.addData(key, value);
        panels.addData(key, value);
    }

    protected Command stopOpMode() {
        return new InstantCommand("StopOpMode", this::requestOpModeStop);
    }

    // ===== Пути Pedro 2 (замена Paths.line/curve(...).linear/constant/tangent из Pedro 3) =====

    /** Прямая с линейной интерполяцией курса от start к end. */
    protected PathChain line(Pose start, Pose end) {
        return follower().pathBuilder()
                .addPath(new BezierLine(start, end))
                .setLinearHeadingInterpolation(start.getHeading(), end.getHeading())
                .build();
    }

    /** Прямая с постоянным курсом heading (радианы). */
    protected PathChain lineConstant(Pose start, Pose end, double heading) {
        return follower().pathBuilder()
                .addPath(new BezierLine(start, end))
                .setConstantHeadingInterpolation(heading)
                .build();
    }

    /** Прямая, курс по касательной (reversed — едем задом). */
    protected PathChain lineTangent(Pose start, Pose end, boolean reversed) {
        com.pedropathing.paths.PathBuilder b = follower().pathBuilder()
                .addPath(new BezierLine(start, end))
                .setTangentHeadingInterpolation();
        if (reversed) b.setReversed();
        return b.build();
    }

    /** Кривая Безье через контрольную точку с линейной интерполяцией курса. */
    protected PathChain curve(Pose start, Pose control, Pose end) {
        return follower().pathBuilder()
                .addPath(new BezierCurve(start, control, end))
                .setLinearHeadingInterpolation(start.getHeading(), end.getHeading())
                .build();
    }
}
