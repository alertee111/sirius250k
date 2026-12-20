package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Проверяет, совпадают ли направления моторов (как их командует Pedro 2) с одометрией.
 * Робот сам коротко едет: вперёд, влево и поворачивает против часовой.
 * Для каждого движения показывает, что увидела одометрия (в координатах робота), и OK / НАОБОРОТ.
 * Если хоть что-то НАОБОРОТ — Pedro в автономке будет ехать/крутиться не туда.
 *
 * ЗАПУСТИТЬ ПЕРВЫМ ДЕЛОМ после переезда на Pedro 2.
 */
@Configurable
@TeleOp(name = "DriveDirectionCheck", group = "Tests")
public class DriveDirectionCheck extends LinearOpMode {
    public static double power = 0.3;
    public static long moveMs = 400;
    public static long settleMs = 500;

    private Follower follower;
    private final String[] results = new String[3];

    @Override
    public void runOpMode() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        follower = Constants.createFollower(hardwareMap);
        follower.setStartingPose(new Pose(72, 72, 0));
        follower.update();

        telemetry.addLine("Робот сам проедет вперёд, влево и повернёт налево (по ~10 см).");
        telemetry.addLine("Освободи место вокруг, нажми Start и не трогай робота.");
        telemetry.update();
        waitForStart();

        follower.startTeleopDrive();
        results[0] = check("Вперёд", 1, 0, 0);
        results[1] = check("Влево", 0, 1, 0);
        results[2] = check("Поворот налево (против часовой)", 0, 0, 1);

        while (opModeIsActive()) {
            drive(0, 0, 0);
            for (String r : results) telemetry.addLine(r);
            telemetry.addLine("");
            telemetry.addLine("Пришли эти три строки.");
            telemetry.update();
        }
    }

    /** Команда в координатах робота: forward, strafe (+ влево), turn (+ против часовой). */
    private void drive(double forward, double strafe, double turn) {
        follower.setTeleOpDrive(forward, strafe, turn, true);
        follower.update();
    }

    private String check(String name, double forward, double strafe, double turn) {
        follower.update();
        Pose before = follower.getPose();

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.milliseconds() < moveMs) {
            drive(forward * power, strafe * power, turn * power);
        }
        timer.reset();
        while (opModeIsActive() && timer.milliseconds() < settleMs) {
            drive(0, 0, 0);
        }

        Pose after = follower.getPose();
        double h = before.getHeading();
        double dxField = after.getX() - before.getX(), dyField = after.getY() - before.getY();
        // В координатах робота (по позе до движения)
        double dForward = dxField * Math.cos(h) + dyField * Math.sin(h);
        double dLeft = -dxField * Math.sin(h) + dyField * Math.cos(h);
        double dTurnDeg = Math.toDegrees(AngleUnit.normalizeRadians(after.getHeading() - h));

        double measured = forward != 0 ? dForward : strafe != 0 ? dLeft : dTurnDeg;
        String verdict = Math.abs(measured) < (turn != 0 ? 2 : 0.5) ? "НЕ ДВИГАЛСЯ?"
                : measured > 0 ? "OK" : "НАОБОРОТ";
        return String.format("%s: %s  (вперёд %.1f\", влево %.1f\", поворот %.1f°)",
                name, verdict, dForward, dLeft, dTurnDeg);
    }
}
