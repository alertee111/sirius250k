package org.firstinspires.ftc.teamcode.robot.util.control;

import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Можно ли подавать следующий мяч в шутер.
 * Подача разрешена, только когда скорость маховика держится в коридоре ±tolerance от цели
 * непрерывно stableMs. Как только мяч вылетел и скорость просела — подача сразу запрещена,
 * пока маховик не восстановится и не постоит на скорости. Так каждый мяч летит с одной скоростью.
 */
public class FeedReadiness {
    private final ElapsedTime inBandTimer = new ElapsedTime();
    private boolean inBand = false;

    /** Вызывать каждый цикл. Возвращает true, если можно подавать. */
    public boolean update(double target, double velocity, double tolerance, double stableMs) {
        boolean nowInBand = target > 0 && Math.abs(target - velocity) <= tolerance;
        if (nowInBand && !inBand) inBandTimer.reset();
        inBand = nowInBand;
        return inBand && inBandTimer.milliseconds() >= stableMs;
    }

    /** Сколько скорость уже стоит в коридоре, мс (0 — не в коридоре). */
    public double stableForMs() {
        return inBand ? inBandTimer.milliseconds() : 0;
    }

    public void reset() {
        inBand = false;
    }
}
