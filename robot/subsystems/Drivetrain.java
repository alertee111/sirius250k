package org.firstinspires.ftc.teamcode.robot.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.configurables.annotations.IgnoreConfigurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.robot.aiming.AimMath;
import org.firstinspires.ftc.teamcode.robot.util.input.StickShaper;

import dev.nextftc.core.subsystems.Subsystem;
import dev.nextftc.extensions.pedro.PedroComponent;

/**
 * База (мекан) через Pedro Follower: ручная езда, поза, скорость.
 * Follower создаёт и обновляет PedroComponent (follower.update() — в начале каждого цикла).
 */
@Configurable
public class Drivetrain implements Subsystem {
    @IgnoreConfigurable
    public static final Drivetrain INSTANCE = new Drivetrain();

    /** Множитель скорости в медленном режиме. */
    public static double slowSpeedScale = 0.5;
    /** Дополнительный множитель для поворота. */
    public static double turnScale = 0.65;

    private boolean teleOpStarted = false;

    private Drivetrain() {
    }

    @Override
    public void initialize() {
        teleOpStarted = false;
    }

    public Follower follower() {
        return PedroComponent.follower();
    }

    /** Множитель скорости: slowSpeedScale, если slow, иначе 1. */
    public static double speedScale(boolean slow) {
        return slow ? slowSpeedScale : 1;
    }

    /** Плавный множитель скорости по аналоговому триггеру: 0 → 1, полностью нажат → slowSpeedScale. */
    public static double speedScaleFromTrigger(double trigger) {
        return 1 - (1 - slowSpeedScale) * trigger;
    }

    /** Перевести follower в ручное управление (вызывается автоматически при первом drive()). */
    public void startTeleOp() {
        follower().startTeleopDrive();
        teleOpStarted = true;
    }

    /** Ручная езда. forward/strafe/turn в диапазоне -1..1 (+ вперёд, + влево, + против часовой). */
    public void drive(double forward, double strafe, double turn, boolean fieldCentric) {
        if (!teleOpStarted) startTeleOp();
        follower().setTeleOpDrive(forward, strafe, turn, !fieldCentric);
    }

    /** Езда со стиков: левый — движение, правый X — поворот (с turnScale). */
    public void driveWithSticks(StickShaper sticks, boolean fieldCentric, double speedScale) {
        double forward = -sticks.leftY() * speedScale;
        double strafe = -sticks.leftX() * speedScale;
        double turn = -sticks.rightX() * speedScale * turnScale;
        drive(forward, strafe, turn, fieldCentric);
    }

    public Pose pose() {
        return follower().getPose();
    }

    public void setPose(Pose pose) {
        follower().setPose(pose);
    }

    /** Линейная скорость робота, дюйм/с. */
    public double speed() {
        return Math.hypot(AimMath.vx(follower()), AimMath.vy(follower()));
    }

    public void addTelemetry(Telemetry telemetry) {
        Pose pose = pose();
        telemetry.addData("x", pose.getX());
        telemetry.addData("y", pose.getY());
        telemetry.addData("heading", Math.toDegrees(pose.getHeading()));
    }
}
