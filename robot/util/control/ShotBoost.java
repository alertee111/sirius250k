package org.firstinspires.ftc.teamcode.robot.util.control;

/**
 * Добавка к скорости шутера при стрельбе очередью — растёт с каждым мячом.
 *
 * Первый мяч уходит на обычной скорости (маховик полностью разогнан). Каждый мяч отнимает скорость,
 * и при подаче подряд шутер не успевает восстановиться — каждый следующий летит слабее предыдущего.
 * Поэтому цель поднимается:
 *   1-й мяч: 0;  2-й: boost;  3-й: boost + step;  4-й: boost + 2·step; …  (не больше maxBoost)
 * Номер мяча — по просадкам скорости (ниже цели на detectDrop) или по времени от 1-го мяча
 * (каждые intervalMs — следующий мяч), что больше: при подаче подряд просадки сливаются и не ловятся.
 * Отпустил кнопку стрельбы — сброс.
 */
public class ShotBoost {
    private int shots = 0;
    private int ball = 1;
    private boolean below = false;
    private long firstShotNs = 0;

    /**
     * @param shooting   кнопка стрельбы зажата
     * @param baseTarget цель без добавки, тик/с
     * @param velocity   текущая скорость, тик/с
     * @param detectDrop просадка ниже цели = мяч вылетел, тик/с
     * @param boost      добавка для 2-го мяча, тик/с
     * @param step       ещё столько за каждый следующий мяч (3-й, 4-й, …), тик/с
     * @param intervalMs примерное время между мячами при подаче подряд, мс
     * @param maxBoost   добавка не больше этого, тик/с
     * @return добавка к цели, тик/с
     */
    public double update(boolean shooting, double baseTarget, double velocity, double detectDrop,
                         double boost, double step, double intervalMs, double maxBoost) {
        if (!shooting || baseTarget <= 0) {
            shots = 0;
            ball = 1;
            below = false;
            return 0;
        }
        boolean nowBelow = velocity < baseTarget - detectDrop;
        if (nowBelow && !below) {   // новая просадка = мяч вылетел
            shots++;
            if (shots == 1) firstShotNs = System.nanoTime();
        }
        below = nowBelow;

        if (shots == 0) {
            ball = 1;
            return 0;
        }
        double msSinceFirst = (System.nanoTime() - firstShotNs) / 1e6;
        int byTime = intervalMs > 0 ? 2 + (int) (msSinceFirst / intervalMs) : 2;
        ball = Math.max(shots + 1, byTime);   // какой мяч сейчас на очереди
        return Math.min(maxBoost, boost + step * (ball - 2));
    }

    /** Сколько просадок (вылетевших мячей) поймано в текущей очереди. */
    public int getShots() {
        return shots;
    }

    /** Какой по счёту мяч сейчас на очереди (1 — первый). */
    public int getBall() {
        return ball;
    }
}
