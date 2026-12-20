package org.firstinspires.ftc.teamcode.robot.commands;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.PathChain;

import dev.nextftc.core.commands.Command;
import dev.nextftc.extensions.pedro.PedroComponent;

/**
 * Езда по пути Pedro 2 как команда NextFTC.
 *
 * Отличие от {@code dev.nextftc.extensions.pedro.FollowPath}: если команду остановили раньше,
 * чем follower доехал (race / timeout / until), езда прерывается — FollowPath в этом случае
 * продолжает ехать, т.к. ParallelRaceGroup останавливает детей с interrupted = false.
 */
public class Follow extends Command {
    private final PathChain path;
    private final boolean holdEnd;
    private final double maxPower;
    private final Runnable beforeStart;

    /**
     * @param holdEnd     держать конечную точку после прибытия
     * @param maxPower    ограничение мощности 0..1
     * @param beforeStart что сделать с путём прямо перед стартом (например, сменить торможение); может быть null
     */
    public Follow(PathChain path, boolean holdEnd, double maxPower, Runnable beforeStart) {
        this.path = path;
        this.holdEnd = holdEnd;
        this.maxPower = maxPower;
        this.beforeStart = beforeStart;
        named("Follow");
    }

    public Follow(PathChain path, boolean holdEnd, double maxPower) {
        this(path, holdEnd, maxPower, null);
    }

    public Follow(PathChain path) {
        this(path, true, 1.0);
    }

    public Follow(Path path) {
        this(new PathChain(path));
    }

    private static Follower follower() {
        return PedroComponent.follower();
    }

    @Override
    public boolean isDone() {
        return !follower().isBusy();
    }

    @Override
    public void start() {
        if (beforeStart != null) beforeStart.run();
        follower().followPath(path, maxPower, holdEnd);
    }

    @Override
    public void stop(boolean interrupted) {
        // Не доехали (прервали снаружи) — остановить езду, чтобы следующая команда начала с места
        if (follower().isBusy()) follower().breakFollowing();
    }
}
