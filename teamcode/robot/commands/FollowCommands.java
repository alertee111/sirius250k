package org.firstinspires.ftc.teamcode.robot.commands;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.PathChain;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.delays.Delay;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.commands.groups.ParallelDeadlineGroup;
import dev.nextftc.core.commands.groups.ParallelGroup;
import dev.nextftc.core.commands.groups.ParallelRaceGroup;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;
import dev.nextftc.extensions.pedro.PedroComponent;

import java.util.function.BooleanSupplier;

/**
 * Готовые команды следования по пути (NextFTC + Pedro 2). Для сложных случаев удобнее {@link FollowCommandBuilder}.
 */
public final class FollowCommands {
    private FollowCommands() {
    }

    private static Follower follower() {
        return PedroComponent.follower();
    }

    // ===== Базовое =====

    /** Доехать (с удержанием конечной точки, как followPath по умолчанию). */
    public static Command follow(PathChain path) {
        return new Follow(path);
    }

    /** Удерживать текущую позицию. */
    public static Command holdHere() {
        return new InstantCommand(() -> follower().holdPoint(follower().getPose())).named("HoldHere");
    }

    // ===== Скорость =====

    /** Медленно: мощность не выше speed (0..1). */
    public static Command slowFollow(PathChain path, double speed) {
        return new Follow(path, true, speed);
    }

    public static Command slowFollow(PathChain path) {
        return slowFollow(path, 0.4);
    }

    /** Быстро: полная мощность и более сильное торможение в конце (brakingStrength). */
    public static Command fastFollow(PathChain path) {
        return fastFollow(path, 1.0, 1.3);
    }

    public static Command fastFollow(PathChain path, double maxPower, double brakingStrength) {
        return new Follow(path, true, maxPower, () -> setBrakingStrength(path, brakingStrength));
    }

    /** Торможение для всех отрезков цепочки (меняет сам путь). */
    public static void setBrakingStrength(PathChain path, double brakingStrength) {
        for (int i = 0; i < path.size(); i++) path.getPath(i).setBrakingStrength(brakingStrength);
    }

    /** С какой доли пути начинать торможение (меняет сам путь). */
    public static void setBrakingStart(PathChain path, double brakingStart) {
        for (int i = 0; i < path.size(); i++) path.getPath(i).setBrakingStart(brakingStart);
    }

    // ===== Вместе с другими командами =====

    /** Путь и команда параллельно; конец — когда закончатся оба. */
    public static Command followWith(PathChain path, Command other) {
        return new ParallelGroup(follow(path), other);
    }

    /** Команда работает, пока едем; по прибытии отменяется. */
    public static Command followWithUntilArrived(PathChain path, Command other) {
        return new ParallelDeadlineGroup(follow(path), other);
    }

    /** Кто первый закончится — путь или команда. */
    public static Command followRace(PathChain path, Command other) {
        return new ParallelRaceGroup(follow(path), other);
    }

    // ===== Триггеры по прогрессу пути =====

    public static final class AtProgress {
        public final double t;
        public final Command command;

        private AtProgress(double t, Command command) {
            this.t = t;
            this.command = command;
        }
    }

    /** Триггер: запустить command, когда t текущего отрезка пути достигнет t (0..1). */
    public static AtProgress at(double t, Command command) {
        return new AtProgress(t, command);
    }

    public static Command followWithTriggers(PathChain path, AtProgress... triggers) {
        Command[] all = new Command[triggers.length + 1];
        all[0] = follow(path);
        for (int i = 0; i < triggers.length; i++)
            all[i + 1] = onProgress(triggers[i].t, triggers[i].command);
        return new ParallelGroup(all);
    }

    public static Command followWithTriggersUntilArrived(PathChain path, AtProgress... triggers) {
        Command[] all = new Command[triggers.length];
        for (int i = 0; i < triggers.length; i++)
            all[i] = onProgress(triggers[i].t, triggers[i].command);
        return new ParallelDeadlineGroup(follow(path), all);
    }

    public static Command followWithTriggerAtSegment(PathChain path, int segment, double t, Command command) {
        Command trigger = new SequentialGroup(
                new WaitUntil(() -> follower().isBusy()
                        && follower().getChainIndex() == segment
                        && follower().getCurrentTValue() >= t),
                command);
        return new ParallelGroup(follow(path), trigger);
    }

    public static Command onProgress(double t, Command command) {
        return new SequentialGroup(
                new WaitUntil(() -> follower().isBusy() && follower().getCurrentTValue() >= t),
                command);
    }

    public static Command onRemainingDistance(double inches, Command command) {
        return new SequentialGroup(
                new WaitUntil(() -> follower().isBusy() && follower().getTotalDistanceRemaining() <= inches),
                command);
    }

    public static Command followWithRemainingDistance(PathChain path, double inches, Command command) {
        return new ParallelGroup(follow(path), onRemainingDistance(inches, command));
    }

    // ===== Досрочное завершение =====

    public static Command followUntil(PathChain path, BooleanSupplier condition) {
        return new SequentialGroup(follow(path).until(condition), holdHere());
    }

    public static Command followWithTimeout(PathChain path, long timeoutMs) {
        return new SequentialGroup(
                new ParallelRaceGroup(follow(path), new Delay(timeoutMs / 1000.0)),
                holdHere());
    }

    public static Command followToParametricEnd(PathChain path) {
        return new ParallelRaceGroup(
                follow(path),
                new WaitUntil(() -> follower().isBusy() && follower().atParametricEnd()));
    }

    /** Закончить, когда до конца меньше inches и скорость ниже velocityConstraint пути. */
    public static Command followLenient(PathChain path, double inches) {
        return new ParallelRaceGroup(
                follow(path),
                new WaitUntil(() -> isNearEndAndSlow(inches)));
    }

    static boolean isNearEndAndSlow(double inches) {
        Follower f = follower();
        return f.isBusy()
                && f.getTotalDistanceRemaining() < inches
                && Math.abs(f.getTangentialVelocity()) < f.getConstraints().getVelocityConstraint();
    }
}
