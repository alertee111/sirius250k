package org.firstinspires.ftc.teamcode.robot.aiming;

import com.pedropathing.geometry.Pose;

/** Какая цель сейчас выбрана: правая/левая и ближняя/дальняя точка прицеливания. */
public class GoalSelector {
    private boolean rightSide = true;
    private boolean far = false;

    public Pose goal() {
        return goal(rightSide);
    }

    public Pose goal(boolean rightSide) {
        if (rightSide)
            return far ? FieldPoses.RIGHT_GOAL_FAR : FieldPoses.rightGoalNear();
        return far ? FieldPoses.LEFT_GOAL_FAR : FieldPoses.LEFT_GOAL_NEAR;
    }

    /** Сторона по Y робота: нижняя половина поля (y < 72) — правая цель. */
    public void selectSideByY(Pose robotPose) {
        rightSide = robotPose.getY() < FieldPoses.FIELD_CENTER;
    }

    public boolean isRightSide() {
        return rightSide;
    }

    public void setRightSide(boolean rightSide) {
        this.rightSide = rightSide;
    }

    public void toggleSide() {
        rightSide = !rightSide;
    }

    public boolean isFar() {
        return far;
    }

    public void setFar(boolean far) {
        this.far = far;
    }

    public void toggleFar() {
        far = !far;
    }

    /** Сбросить в исходное состояние (правая, ближняя). */
    public void reset() {
        rightSide = true;
        far = false;
    }
}
