package org.firstinspires.ftc.teamcode.pedroPathing;

import com.pedropathing.control.FilteredPIDFCoefficients;
import com.pedropathing.control.PIDFCoefficients;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.FollowerConstants;
import com.pedropathing.ftc.FollowerBuilder;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.localization.Localizer;
import com.pedropathing.paths.PathConstraints;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Настройки Pedro Pathing 2.
 *
 * ВНИМАНИЕ: в старом проекте стоял Pedro 3 (Foresight). Его коэффициенты к Pedro 2 напрямую не подходят.
 * Перенесено: имена и направления моторов, Pinpoint (офсеты, направления), максимальные скорости и
 * замедления (xVelocity / yVelocity / *ZeroPowerAcceleration — те же физические величины).
 * PIDF перевода/курса/драйва — стартовые, их надо подобрать опмодом Tuning (вкладка Manual).
 */
public class Constants {

    /**
     * «Перед» робота развёрнут на 180° относительно исходного (раньше вперёд ехал назад, вправо — влево).
     * Pinpoint оставлен как был (иначе дуга при повороте), а разворот одометрии делает
     * {@link RotatedLocalizer} — прибавляет этот угол к heading.
     */
    public static final double ROBOT_FRONT_OFFSET_RAD = Math.PI;

    public static FollowerConstants followerConstants = new FollowerConstants()
            // TODO: взвесить робота, кг
            .mass(10.65)
            // Pedro 3: naturalForwardDeceleration = 37.91, naturalStrafeDeceleration = 72.34
            .forwardZeroPowerAcceleration(-37.91258359047222)
            .lateralZeroPowerAcceleration(-72.34231670090922)
            // TODO: подобрать в Tuning → Manual (Translational / Heading / Drive / Centripetal Tuner)
            .translationalPIDFCoefficients(new PIDFCoefficients(0.15, 0, 0.01, 0.015))
            .headingPIDFCoefficients(new PIDFCoefficients(1.5, 0, 0.05, 0.01))
            .drivePIDFCoefficients(new FilteredPIDFCoefficients(0.025, 0, 0.00001, 0.6, 0.01))
            .centripetalScaling(0.0005);

    // Порты на своих местах (Expansion: 1=fl, 2=bl; Control: 1=fr, 2=br), левая сторона FORWARD, правая REVERSE.
    // Проверить опмодом DriveDirectionCheck: вперёд / влево / поворот должны быть OK.
    public static MecanumConstants driveConstants = new MecanumConstants()
            .maxPower(1)
            .leftFrontMotorName("fl")
            .rightFrontMotorName("fr")
            .leftRearMotorName("bl")
            .rightRearMotorName("br")
            .leftFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .rightFrontMotorDirection(DcMotorSimple.Direction.FORWARD)
            .leftRearMotorDirection(DcMotorSimple.Direction.REVERSE)
            .rightRearMotorDirection(DcMotorSimple.Direction.FORWARD)
            // Pedro 3: maxAchievableForwardVelocity / maxAchievableStrafeVelocty, дюйм/с
            .xVelocity(78.30792161981344)
            .yVelocity(60.80125593429197);

    /**
     * Pinpoint. Офсеты, мм — найдены опмодом PinpointOffsetFinder (поворот на месте).
     * В Pedro 3 это были xPodOffset = 30.4 / yPodOffset = -150.0; в Pedro 2 те же числа идут
     * в forwardPodY / strafePodX (оба передаются в Pinpoint.setOffsets(x, y) в том же порядке).
     * Направления подов — исходные, НЕ менять при развороте «переда» (см. ROBOT_FRONT_OFFSET_RAD).
     */
    public static PinpointConstants localizerConstants = new PinpointConstants()
            .hardwareMapName("pinpoint")
            .distanceUnit(DistanceUnit.MM)
            // Перемерено PinpointOffsetFinder 2026-12-17 на этом роботе (4 поворота).
            // Было 30.4 / -150.0 (скопировано из 2robots_code) — поза уезжала при поворотах.
            .forwardPodY(78.2)
            .strafePodX(108.1)
            .encoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD)
            .forwardEncoderDirection(GoBildaPinpointDriver.EncoderDirection.FORWARD)
            .strafeEncoderDirection(GoBildaPinpointDriver.EncoderDirection.REVERSED);

    /** tValue, timeout (мс), brakingStrength, brakingStart. */
    public static PathConstraints pathConstraints = new PathConstraints(0.99, 100, 1, 1);

    /** Одометрия с развёрнутым на ROBOT_FRONT_OFFSET_RAD «передом». */
    public static Localizer createLocalizer(HardwareMap hardwareMap) {
        return new RotatedLocalizer(new PinpointLocalizer(hardwareMap, localizerConstants), ROBOT_FRONT_OFFSET_RAD);
    }

    public static Follower createFollower(HardwareMap hardwareMap) {
        return new FollowerBuilder(followerConstants, hardwareMap)
                .setLocalizer(createLocalizer(hardwareMap))
                .mecanumDrivetrain(driveConstants)
                .pathConstraints(pathConstraints)
                .build();
    }
}
