package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsDrawing;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

import dev.nextftc.core.components.BindingsComponent;
import dev.nextftc.extensions.pedro.PedroComponent;
import dev.nextftc.ftc.Gamepads;
import dev.nextftc.ftc.NextFTCOpMode;

/**
 * Точность езды Pedro в цифрах: робот ездит по кругу одни и те же отрезки и после каждого
 * меряет, насколько промахнулся мимо конечной точки и за сколько доехал.
 * Запускать до и после подбора PIDF (опмод Tuning) — сразу видно, стало лучше или хуже.
 *
 * Режим (mode, меняется в Panels до Start):
 *   0 — ЛИНИЯ: вперёд distance и назад (drive PIDF, торможение)
 *   1 — КВАДРАТ: стороны distance, курс не меняется (translational PIDF, боком)
 *   2 — КВАДРАТ С ПОВОРОТОМ: курс поворачивает на 90° на каждой стороне (heading PIDF)
 *   3 — ПОВОРОТ: на месте по 90° (heading PIDF)
 *
 * Робот ставить в центр поля (старт 72, 72, курс 0), вокруг нужно distance + 1 плитка места.
 * △ — сбросить статистику. Stop — остановить.
 * Хорошо: позиция < 1", курс < 2°. Плохо: > 2" или > 5° — подбирай PIDF в Tuning → Manual.
 */
@Configurable
@TeleOp(name = "PathAccuracyTest", group = "!1Tests")
public class PathAccuracyTest extends NextFTCOpMode {
    public static int mode = 0;
    /** Длина отрезка, дюймы. */
    public static double distance = 48;
    /** Сколько стоять в конце отрезка перед замером (робот дотягивает в точку), мс. */
    public static double settleMs = 500;
    /** Ограничение мощности, 1 = полная. */
    public static double maxPower = 1.0;

    private static final Pose START = new Pose(72, 72, 0);
    private static final String[] MODE_NAMES = {"ЛИНИЯ", "КВАДРАТ", "КВАДРАТ С ПОВОРОТОМ", "ПОВОРОТ"};

    private final List<Pose> targets = new ArrayList<>();
    private final ElapsedTime segmentTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();

    private int index = 0;
    private boolean settling = false;
    private double lastDriveMs = 0;

    // Статистика
    private int count = 0;
    private double sumPos = 0, maxPos = 0, sumHeading = 0, maxHeading = 0, sumTime = 0;
    private String last = "—";

    public PathAccuracyTest() {
        addComponents(new PedroComponent(Constants::createFollower), BindingsComponent.INSTANCE);
    }

    private Follower follower() {
        return PedroComponent.follower();
    }

    @Override
    public void onInit() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        follower().setStartingPose(START);
        buildTargets();
        index = 0;
        resetStats();
    }

    private void buildTargets() {
        targets.clear();
        double x = START.getX(), y = START.getY(), d = distance;
        switch (mode) {
            case 1:   // квадрат, курс 0
                targets.add(new Pose(x + d, y, 0));
                targets.add(new Pose(x + d, y + d, 0));
                targets.add(new Pose(x, y + d, 0));
                targets.add(new Pose(x, y, 0));
                break;
            case 2:   // квадрат, курс поворачивает
                targets.add(new Pose(x + d, y, Math.toRadians(90)));
                targets.add(new Pose(x + d, y + d, Math.toRadians(180)));
                targets.add(new Pose(x, y + d, Math.toRadians(270)));
                targets.add(new Pose(x, y, 0));
                break;
            case 3:   // поворот на месте
                for (int i = 1; i <= 4; i++) targets.add(new Pose(x, y, Math.toRadians(90 * i % 360)));
                break;
            default:  // линия
                targets.add(new Pose(x + d, y, 0));
                targets.add(new Pose(x, y, 0));
        }
    }

    @Override
    public void onWaitForStart() {
        telemetry.addLine("Режим: " + mode + " — " + MODE_NAMES[Math.max(0, Math.min(3, mode))]
                + "   distance " + distance + "\"");
        telemetry.addLine("Робот в центр поля, курс 0. Режим меняется в Panels до Start.");
        telemetry.update();
    }

    @Override
    public void onStartButtonPressed() {
        buildTargets();   // режим/дистанцию могли поменять в Panels во время init
        Gamepads.gamepad1().triangle().whenBecomesTrue(this::resetStats);
        follower().setMaxPower(maxPower);
        follower().activateAllPIDFs();
        startSegment();
    }

    private void startSegment() {
        Pose from = index == 0 ? targets.get(targets.size() - 1) : targets.get(index - 1);
        if (count == 0 && index == 0) from = START;
        Pose to = targets.get(index);

        if (mode == 3) {
            follower().turnTo(to.getHeading());
        } else {
            Path path = new Path(new BezierLine(from, to));
            path.setLinearHeadingInterpolation(from.getHeading(), to.getHeading());
            follower().followPath(path, true);   // держать точку в конце
        }
        segmentTimer.reset();
        settling = false;
    }

    @Override
    public void onUpdate() {
        Follower f = follower();
        boolean moving = mode == 3 ? f.isTurning() || f.isBusy() : f.isBusy();

        if (!moving && !settling) {
            settling = true;
            lastDriveMs = segmentTimer.milliseconds();
            settleTimer.reset();
        }

        if (settling && settleTimer.milliseconds() >= settleMs) {
            record(f.getPose(), targets.get(index));
            index = (index + 1) % targets.size();
            startSegment();
        }

        show(f.getPose());
    }

    private void record(Pose pose, Pose target) {
        double pos = Math.hypot(pose.getX() - target.getX(), pose.getY() - target.getY());
        double heading = Math.abs(Math.toDegrees(angleDiff(pose.getHeading(), target.getHeading())));
        count++;
        sumPos += pos;
        sumHeading += heading;
        sumTime += lastDriveMs;
        maxPos = Math.max(maxPos, pos);
        maxHeading = Math.max(maxHeading, heading);
        last = String.format(Locale.US, "%.2f\"  %.1f°  %.0f мс", pos, heading, lastDriveMs);
    }

    private void resetStats() {
        count = 0;
        sumPos = maxPos = sumHeading = maxHeading = sumTime = 0;
        last = "—";
    }

    private void show(Pose pose) {
        Pose target = targets.get(index);
        telemetry.addLine("Режим: " + MODE_NAMES[Math.max(0, Math.min(3, mode))] + "   отрезок " + (index + 1) + "/" + targets.size());
        telemetry.addLine("--- промах в конце отрезка ---");
        telemetry.addData("последний", last);
        if (count > 0) {
            telemetry.addData("средний", String.format(Locale.US, "%.2f\"  %.1f°  %.0f мс",
                    sumPos / count, sumHeading / count, sumTime / count));
            telemetry.addData("худший", String.format(Locale.US, "%.2f\"  %.1f°", maxPos, maxHeading));
        }
        telemetry.addData("замеров", count);
        telemetry.addLine("Хорошо: < 1\" и < 2°. Плохо: > 2\" или > 5° → Tuning → Manual.");
        telemetry.addData("поза", String.format(Locale.US, "x %.1f  y %.1f  %.0f°",
                pose.getX(), pose.getY(), Math.toDegrees(pose.getHeading())));
        telemetry.addLine("△ — сбросить статистику");
        telemetry.update();

        PanelsDrawing.point(target, 2, "gold");
        PanelsDrawing.robot(pose, "white");
        PanelsDrawing.update();
    }

    private static double angleDiff(double a, double b) {
        double d = a - b;
        while (d > Math.PI) d -= 2 * Math.PI;
        while (d <= -Math.PI) d += 2 * Math.PI;
        return d;
    }
}
