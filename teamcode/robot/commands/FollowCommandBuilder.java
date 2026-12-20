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
import dev.nextftc.extensions.pedro.PedroComponent;

import java.util.ArrayList;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Конструктор команды следования по пути (Pedro Pathing 2 + NextFTC).
 *
 * <pre>
 * Command pickup = FollowCommandBuilder.path(pickupPath)
 *         .slow()                              // мощность не выше 0.4
 *         .atProgress(0.3, commands.intake())  // на t = 0.3 включить интейк
 *         .atProgress(0.9, commands.stopIntake())
 *         .during(spinUpShooter)               // работает, пока едем
 *         .timeout(3000)                       // но не дольше 3 сек
 *         .holdAtEnd()                         // после — держим позицию
 *         .build();
 * </pre>
 *
 * Отличия от версии для Pedro 3: maxPathSpeed → maxPower, brakeAggression → brakingStrength;
 * decelerationScale и headingDriveRatio в Pedro 2 нет (вместо них — brakingStart и PIDF курса в Constants).
 */
public final class FollowCommandBuilder {
    private final PathChain path;

    // Модификаторы (null = не трогаем)
    private double maxPower = 1.0;
    private Double brakingStrength;
    private Double brakingStart;

    // Команды рядом с движением
    private final List<Command> alongside = new ArrayList<>(); // ждём их завершения
    private final List<Command> during = new ArrayList<>();    // отменяются по прибытии
    private boolean cancelAlongsideOnArrival = false;

    // Условия завершения
    private BooleanSupplier untilCondition;
    private long timeoutMs = -1;
    private boolean endAtParametric = false;
    private double lenientInches = -1;
    private boolean holdAtEnd = false;

    private FollowCommandBuilder(PathChain path) {
        this.path = path;
    }

    public static FollowCommandBuilder path(PathChain path) {
        return new FollowCommandBuilder(path);
    }

    private static Follower follower() {
        return PedroComponent.follower();
    }

    // ===== Скорость и модификаторы =====

    /** Медленно: maxPower = 0.4. */
    public FollowCommandBuilder slow() {
        return speed(0.4);
    }

    /** Быстро: полная мощность и более сильное торможение в конце. */
    public FollowCommandBuilder fast() {
        maxPower = 1.0;
        brakingStrength = 1.3;
        return this;
    }

    /** Доля от максимальной мощности (0..1). */
    public FollowCommandBuilder speed(double maxPower) {
        this.maxPower = maxPower;
        return this;
    }

    public FollowCommandBuilder brake(double brakingStrength) {
        this.brakingStrength = brakingStrength;
        return this;
    }

    /** Множитель начала торможения (1 — по умолчанию, больше — тормозить раньше). */
    public FollowCommandBuilder brakingStart(double brakingStart) {
        this.brakingStart = brakingStart;
        return this;
    }

    // ===== Другие команды во время езды =====

    /** Запустить со стартом пути. Конец — когда закончатся и путь, и эта команда. */
    public FollowCommandBuilder alongside(Command command) {
        alongside.add(command);
        return this;
    }

    /** Запустить со стартом пути; отменяется, когда путь закончился. */
    public FollowCommandBuilder during(Command command) {
        during.add(command);
        return this;
    }

    /** Запустить, когда t текущего отрезка (0..1) достиг t. */
    public FollowCommandBuilder atProgress(double t, Command command) {
        return when(() -> follower().getCurrentTValue() >= t, command);
    }

    /** То же для конкретного отрезка цепочки (по индексу). */
    public FollowCommandBuilder atProgress(int segment, double t, Command command) {
        return when(() -> follower().getChainIndex() == segment && follower().getCurrentTValue() >= t, command);
    }

    /** Запустить, когда до конца пути осталось не больше inches. */
    public FollowCommandBuilder atRemainingDistance(double inches, Command command) {
        return when(() -> follower().getTotalDistanceRemaining() <= inches, command);
    }

    /** Запустить, когда во время езды выполнится условие. */
    public FollowCommandBuilder when(BooleanSupplier condition, Command command) {
        alongside.add(new SequentialGroup(
                new WaitUntil(() -> follower().isBusy() && condition.getAsBoolean()),
                command));
        return this;
    }

    /**
     * По прибытии отменять и команды из alongside/atProgress (по умолчанию ждём, пока доработают).
     * Без этого триггер, до которого путь не дошёл, будет висеть вечно.
     */
    public FollowCommandBuilder cancelOthersOnArrival() {
        cancelAlongsideOnArrival = true;
        return this;
    }

    // ===== Условия завершения =====

    /** Прекратить езду, как только условие стало true. */
    public FollowCommandBuilder until(BooleanSupplier condition) {
        untilCondition = condition;
        return this;
    }

    /** Прекратить езду через timeoutMs, если не доехали. */
    public FollowCommandBuilder timeout(long timeoutMs) {
        this.timeoutMs = timeoutMs;
        return this;
    }

    /** Закончить на параметрическом конце пути, не дожидаясь полной остановки. */
    public FollowCommandBuilder endAtParametric() {
        endAtParametric = true;
        return this;
    }

    /** Закончить, когда до цели меньше inches и скорость ниже velocityConstraint. */
    public FollowCommandBuilder lenient(double inches) {
        lenientInches = inches;
        return this;
    }

    /** После окончания держать позицию. */
    public FollowCommandBuilder holdAtEnd() {
        holdAtEnd = true;
        return this;
    }

    // ===== Сборка =====

    public Command build() {
        // 1. Сам путь с модификаторами (применяются в момент старта)
        final Double strength = brakingStrength, start = brakingStart;
        Command main = new Follow(path, holdAtEnd, maxPower, () -> {
            if (strength != null) FollowCommands.setBrakingStrength(path, strength);
            if (start != null) FollowCommands.setBrakingStart(path, start);
        });

        // 2. Досрочные завершения
        boolean endsEarly = false;
        if (untilCondition != null) {
            main = main.until(untilCondition);
            endsEarly = true;
        }
        if (endAtParametric) {
            main = new ParallelRaceGroup(main,
                    new WaitUntil(() -> follower().isBusy() && follower().atParametricEnd()));
            endsEarly = true;
        }
        if (lenientInches >= 0) {
            final double inches = lenientInches;
            main = new ParallelRaceGroup(main, new WaitUntil(() -> FollowCommands.isNearEndAndSlow(inches)));
            endsEarly = true;
        }
        if (timeoutMs >= 0) {
            main = new ParallelRaceGroup(main, new Delay(timeoutMs / 1000.0));
            endsEarly = true;
        }

        // 3. Команды, которые отменяются по прибытии
        List<Command> cancelled = new ArrayList<>(during);
        if (cancelAlongsideOnArrival) cancelled.addAll(alongside);
        if (!cancelled.isEmpty())
            main = new ParallelDeadlineGroup(main, cancelled.toArray(new Command[0]));

        // 4. Команды, которых ждём
        if (!cancelAlongsideOnArrival && !alongside.isEmpty()) {
            Command[] all = new Command[alongside.size() + 1];
            all[0] = main;
            for (int i = 0; i < alongside.size(); i++) all[i + 1] = alongside.get(i);
            main = new ParallelGroup(all);
        }

        // 5. Удержание позиции, если езду прервали раньше (при обычном прибытии держит сам follower)
        if (holdAtEnd && endsEarly)
            main = new SequentialGroup(main, FollowCommands.holdHere());
        return main;
    }
}
