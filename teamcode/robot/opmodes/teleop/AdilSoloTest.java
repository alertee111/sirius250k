package org.firstinspires.ftc.teamcode.robot.opmodes.teleop;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** То же, что SoloAdil, но всегда стартует с фиксированной позы (а не с позы из автономки). */
@Configurable
@TeleOp(group = "SoloAdil", name = "AdilSoloTest")
public class AdilSoloTest extends AdilTeleOp {
    /**
     * Стартовая поза, дюймы и градусы — как в AimCheck (правый угол, как Options): робот ставится так же.
     * Было 6.7, 7.875, 90°.
     */
    public static double startX = 6.1;
    public static double startY = 9.1;
    public static double startHeadingDeg = 0;

    @Override
    protected Pose startPose() {
        return new Pose(startX, startY, Math.toRadians(startHeadingDeg));
    }
}
