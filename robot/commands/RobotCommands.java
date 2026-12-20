package org.firstinspires.ftc.teamcode.robot.commands;

import org.firstinspires.ftc.teamcode.robot.Robot;

import dev.nextftc.core.commands.Command;
import dev.nextftc.core.commands.Commands;
import dev.nextftc.core.commands.delays.WaitUntil;
import dev.nextftc.core.commands.groups.SequentialGroup;
import dev.nextftc.core.commands.utility.InstantCommand;

/** Действия робота в виде команд NextFTC — для автономок. */
public final class RobotCommands {
    private RobotCommands() {
    }

    private static Robot robot() {
        return Robot.INSTANCE;
    }

    public static Command intake() {
        return new InstantCommand("Intake", () -> robot().intake());
    }

    public static Command outtake() {
        return new InstantCommand("Outtake", () -> robot().outtake());
    }

    public static Command stopIntake() {
        return new InstantCommand("StopIntake", () -> robot().stopIntake());
    }

    public static Command pushArmUp() {
        return new InstantCommand("PushArmUp", () -> robot().pushArmUp());
    }

    public static Command pushArmDown() {
        return new InstantCommand("PushArmDown", () -> robot().pushArmDown());
    }

    public static Command setShooterEnabled(boolean enabled) {
        return new InstantCommand("Shooter(" + enabled + ")", () -> robot().setShooterEnabled(enabled));
    }

    public static Command setShooterVelocityOffset(double offset) {
        return new InstantCommand("ShooterOffset(" + offset + ")", () -> robot().setShooterVelocityOffset(offset));
    }

    public static Command waitForShooter() {
        return new WaitUntil(() -> robot().isShooterAtSpeed()).named("WaitForShooter");
    }

    /** Включить шутер, дождаться скорости, подавать мячи durationMs, закрыть гейт. */
    public static Command shoot(double durationMs) {
        return new SequentialGroup(
                setShooterEnabled(true),
                waitForShooter(),
                Commands.run(() -> robot().shoot()).endAfter(durationMs / 1000.0),
                new InstantCommand("StopShooting", () -> robot().stopShooting())
        ).named("Shoot(" + durationMs + "ms)");
    }
}
