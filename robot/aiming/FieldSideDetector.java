package org.firstinspires.ftc.teamcode.robot.aiming;

/**
 * Определяет половину поля по координате с мёртвой зоной (гистерезисом),
 * чтобы сторона не дёргалась, когда робот стоит на средней линии.
 */
public class FieldSideDetector {
    private boolean right;

    public FieldSideDetector(boolean startRight) {
        right = startRight;
    }

    /**
     * coordinate < midLine - hysteresis → правая сторона, > midLine + hysteresis → левая,
     * внутри мёртвой зоны — без изменений.
     */
    public boolean update(double coordinate, double midLine, double hysteresis) {
        if (coordinate < midLine - hysteresis) right = true;
        else if (coordinate > midLine + hysteresis) right = false;
        return right;
    }

    public boolean isRight() {
        return right;
    }

    public void setRight(boolean right) {
        this.right = right;
    }

    public void toggle() {
        right = !right;
    }
}
