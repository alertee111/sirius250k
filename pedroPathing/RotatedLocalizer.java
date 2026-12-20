package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.geometry.Pose;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.MathFunctions;
import com.pedropathing.math.Vector;

/**
 * Обёртка над локализатором: «перед» робота повёрнут на headingOffset относительно «переда» одометрии.
 * Позиция центра и скорости (в координатах поля) не меняются, к углу прибавляется headingOffset.
 * Нужна, чтобы развернуть перед робота, не трогая настройки Pinpoint (иначе он ездит по дуге).
 */
public class RotatedLocalizer implements Localizer {
    private final Localizer inner;
    private final double headingOffset;

    /** headingOffset — радианы. */
    public RotatedLocalizer(Localizer inner, double headingOffset) {
        this.inner = inner;
        this.headingOffset = headingOffset;
    }

    private Pose toRobot(Pose odometryPose) {
        return new Pose(odometryPose.getX(), odometryPose.getY(),
                MathFunctions.normalizeAngle(odometryPose.getHeading() + headingOffset));
    }

    private Pose toOdometry(Pose robotPose) {
        return new Pose(robotPose.getX(), robotPose.getY(),
                MathFunctions.normalizeAngle(robotPose.getHeading() - headingOffset));
    }

    @Override
    public Pose getPose() {
        return toRobot(inner.getPose());
    }

    /** Скорость в координатах поля (x, y) + угловая скорость — от сдвига угла не зависит. */
    @Override
    public Pose getVelocity() {
        return inner.getVelocity();
    }

    @Override
    public Vector getVelocityVector() {
        return inner.getVelocityVector();
    }

    @Override
    public void setStartPose(Pose setStart) {
        inner.setStartPose(toOdometry(setStart));
    }

    @Override
    public void setPose(Pose setPose) {
        inner.setPose(toOdometry(setPose));
    }

    @Override
    public void update() {
        inner.update();
    }

    @Override
    public double getTotalHeading() {
        return inner.getTotalHeading();
    }

    @Override
    public double getForwardMultiplier() {
        return inner.getForwardMultiplier();
    }

    @Override
    public double getLateralMultiplier() {
        return inner.getLateralMultiplier();
    }

    @Override
    public double getTurningMultiplier() {
        return inner.getTurningMultiplier();
    }

    @Override
    public void resetIMU() throws InterruptedException {
        inner.resetIMU();
    }

    @Override
    public double getIMUHeading() {
        double heading = inner.getIMUHeading();
        return Double.isNaN(heading) ? heading : MathFunctions.normalizeAngle(heading + headingOffset);
    }

    @Override
    public boolean isNAN() {
        return inner.isNAN();
    }
}
