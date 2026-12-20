package org.firstinspires.ftc.teamcode.robot.aiming;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.pedropathing.geometry.Pose;

/** Точки поля (дюймы, поле 144×144, координаты Pedro) и поза, передаваемая из автономки в телеоп. */
@Configurable
public final class FieldPoses {
    private FieldPoses() {
    }

    /** Середина поля по любой оси. */
    public static final double FIELD_CENTER = 72;

    /** Последняя поза автономки — с неё стартует телеоп. Автономки записывают её в конце. */
    @IgnoreConfigurable
    public static Pose teleOpStartPose = new Pose(0, 0, 0);

    // Цели (корзины)
    /**
     * Центр правой корзины. По нему считается дистанция для скорости шутера (таблица снята по нему).
     * Левая корзина — зеркало по Y (AdilTeleOp.mirrorLeftGoal).
     */
    public static double goalCenterX = 60, goalCenterY = 59;
    /**
     * Передний край корзины — её нижняя сторона (обращённая к роботу), на столько дюймов от центра по Y.
     * На поле в Panels (X вправо, Y вверх) — горизонтальная фиолетовая линия под корзиной.
     */
    public static double goalFrontOffset = 7;
    /** Край от центра влево (по X), дюймы. Точка прицела ездит в этих пределах. */
    public static double goalHalfWidth = 7.5;
    /** Край от центра вправо (по X), дюймы. Справа край короче. */
    public static double goalHalfWidthRight = 5.5;
    /**
     * На сколько дюймов робот должен уйти вбок (по X) от центра корзины, чтобы точка дошла до угла края.
     * Между этим — линейно: ушёл вбок на половину → точка на половине края.
     */
    public static double goalAimSpan = 60;
    /** true: точка едет в ДАЛЬНЮЮ от робота сторону края (робот слева → правая часть корзины). */
    public static boolean goalAimFarSide = true;

    /** Центр правой корзины. */
    public static Pose rightGoalNear() {
        return new Pose(goalCenterX, goalCenterY);
    }

    /**
     * Точка прицела на переднем (нижнем, обращённом к роботу) краю корзины, плавно едет по X:
     * сдвиг точки от центра = сдвиг робота по X от центра × goalHalfWidth / goalAimSpan (линейно, без скачков),
     * при goalAimFarSide — в обратную сторону (дальняя часть корзины).
     * Робот напротив центра — точка в центре края; ушёл вбок на goalAimSpan и дальше — точка в углу края.
     */
    /** Центр переднего края корзины (не двигается за роботом) — точка посередине фиолетовой линии. */
    public static Pose frontCenter(Pose goalCenter, Pose robot) {
        double side = robot.getY() >= goalCenter.getY() ? 1 : -1;   // край — сторона, обращённая к роботу
        return new Pose(goalCenter.getX(), goalCenter.getY() + side * goalFrontOffset);
    }

    public static Pose aimPoint(Pose goalCenter, Pose robot) {
        return aimPoint(goalCenter, robot, goalAimFarSide);
    }

    /** То же, но направление движения точки задаётся явно (farSide: в дальнюю сторону или к роботу). */
    public static Pose aimPoint(Pose goalCenter, Pose robot, boolean farSide) {
        // Доля пути до угла: -1 … +1, линейно по X робота
        double t = goalAimSpan > 0 ? (robot.getX() - goalCenter.getX()) / goalAimSpan : 0;
        t = Math.max(-1, Math.min(1, t));
        if (farSide) t = -t;
        double shift = t > 0 ? t * goalHalfWidthRight : t * goalHalfWidth;   // справа край короче
        double side = robot.getY() >= goalCenter.getY() ? 1 : -1;   // край — сторона, обращённая к роботу
        return new Pose(goalCenter.getX() + shift, goalCenter.getY() + side * goalFrontOffset);
    }
    public static final Pose LEFT_GOAL_NEAR = new Pose(58, 86);
    public static final Pose RIGHT_GOAL_FAR = new Pose(56, 50);
    public static final Pose LEFT_GOAL_FAR = new Pose(58, 88);

    // Позы для сброса одометрии (робот прижат в угол)
    public static final Pose RIGHT_RESET_POSE = new Pose(6.1, 9.1, 0);
    public static final Pose LEFT_RESET_POSE = new Pose(6.1, 135, 0);

    /** Поза в градусах: deg(x, y, headingDeg). */
    public static Pose deg(double x, double y, double headingDeg) {
        return new Pose(x, y, Math.toRadians(headingDeg));
    }
}
