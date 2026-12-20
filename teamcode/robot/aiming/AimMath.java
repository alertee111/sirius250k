package org.firstinspires.ftc.teamcode.robot.aiming;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;

import org.firstinspires.ftc.teamcode.robot.util.math.BilinearLut;

/**
 * Чистая математика прицеливания: без состояния, цель всегда передаётся явно.
 * Углы турели — в градусах относительно носа робота.
 *
 * «Предсказанная поза» — где окажется робот к моменту, когда мяч долетит до цели
 * (для стрельбы на ходу).
 */
@Configurable
public final class AimMath {
    private AimMath() {
    }

    /** Задержка системы, добавляется ко времени полёта, сек. */
    public static double latencySec = 0.05;
    /** На сколько секунд вперёд упреждать поворот робота. */
    public static double headingLookaheadSec = 0.1;

    /**
     * Сдвиг нуля турели относительно «переда» робота в одометрии, градусы.
     * 0 — как в версии, где турель вставала правильно. Если турель целится ровно в обратную сторону — 180.
     */
    public static double turretZeroOffsetDeg = 0;

    /** Время полёта мяча, сек, по |dx| и |dy| до цели, дюймы. */
    private static final BilinearLut FLIGHT_TIME = BilinearLut.builder()
            .add(0, 0, 0.26).add(50, 0, 0.64).add(100, 0, 1.02)
            .add(0, 40, 0.57).add(50, 40, 0.75).add(100, 40, 1.08)
            .add(0, 80, 0.87).add(50, 80, 0.98).add(100, 80, 1.23)
            .build();

    // ===== Скорость робота (Pedro 2) =====

    /** Скорость робота по X поля, дюйм/с. */
    public static double vx(Follower follower) {
        Vector v = follower.getVelocity();
        return v == null ? 0 : v.getXComponent();
    }

    /** Скорость робота по Y поля, дюйм/с. */
    public static double vy(Follower follower) {
        Vector v = follower.getVelocity();
        return v == null ? 0 : v.getYComponent();
    }

    /** Угловая скорость, рад/с. */
    public static double omega(Follower follower) {
        return follower.getAngularVelocity();
    }

    // ===== Предсказание позы =====

    public static Pose predictPose(Pose pose, double vx, double vy, double omega, Pose goal) {
        double time = 0;
        for (int i = 0; i < 3; i++) {
            double dx = Math.abs(goal.getX() - pose.getX() - vx * time);
            double dy = Math.abs(goal.getY() - pose.getY() - vy * time);
            time = FLIGHT_TIME.get(dx, dy) + latencySec;
        }
        return new Pose(pose.getX() + vx * time, pose.getY() + vy * time,
                pose.getHeading() + omega * headingLookaheadSec);
    }

    public static Pose predictPose(Follower follower, Pose goal) {
        return predictPose(follower.getPose(), vx(follower), vy(follower), omega(follower), goal);
    }

    // ===== Дистанция =====

    public static double distance(Pose from, Pose goal) {
        return Math.hypot(goal.getX() - from.getX(), goal.getY() - from.getY());
    }

    public static double distance(Follower follower, Pose goal) {
        return distance(follower.getPose(), goal);
    }

    public static double predictedDistance(Pose pose, double vx, double vy, double omega, Pose goal) {
        return distance(predictPose(pose, vx, vy, omega, goal), goal);
    }

    public static double predictedDistance(Follower follower, Pose goal) {
        return distance(predictPose(follower, goal), goal);
    }

    // ===== Угол турели =====

    /** Угол турели, чтобы из позы robot смотреть на goal. */
    public static double angleToGoal(Pose robot, Pose goal) {
        return Math.toDegrees(Math.atan2(goal.getY() - robot.getY(), goal.getX() - robot.getX()) - robot.getHeading())
                + turretZeroOffsetDeg;
    }

    /** Угол турели на цель. shootOnMove — с упреждением по скорости робота. */
    public static double turretAngleToGoal(Follower follower, Pose goal, boolean shootOnMove) {
        Pose from = shootOnMove ? predictPose(follower, goal) : follower.getPose();
        return angleToGoal(from, goal);
    }

    /** Угол турели для режима FIELD_CENTRIC: смотреть вдоль поля в сторону выбранной цели (±90°). */
    public static double fieldCentricTurretAngle(Follower follower, boolean rightSide) {
        double heading = follower.getPose().getHeading() + omega(follower) * headingLookaheadSec;
        return (rightSide ? 90 : -90) - Math.toDegrees(heading) + turretZeroOffsetDeg;
    }

    // ===== Зеркалирование =====

    /** Зеркало точки относительно линии x = midLine. */
    public static Pose mirrorX(Pose pose, double midLine) {
        return new Pose(2 * midLine - pose.getX(), pose.getY(), pose.getHeading());
    }

    /** Зеркало точки относительно линии y = midLine. */
    public static Pose mirrorY(Pose pose, double midLine) {
        return new Pose(pose.getX(), 2 * midLine - pose.getY(), pose.getHeading());
    }
}
