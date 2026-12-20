package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ftc.localization.constants.PinpointConstants;
import com.pedropathing.ftc.localization.localizers.PinpointLocalizer;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;

/**
 * Сам находит офсеты подов Pinpoint: робот крутится на месте на 180° (spins раз), Pinpoint с нулевыми
 * офсетами показывает, куда «уехала» отслеживаемая точка, и из этого считаются офсеты.
 * Результат — в мм: forwardPodY / strafePodX для Constants.localizerConstants. Направления подов берутся из Constants.
 * (В Pedro 2 Tuning есть похожий «Offsets Tuner», но там крутить надо руками.)
 *
 * Робот поставить на поле со свободным местом вокруг, нажать Start и не трогать.
 */
@Configurable
@TeleOp(name = "PinpointOffsetFinder", group = "Tests")
public class PinpointOffsetFinder extends LinearOpMode {
    /** Мощность поворота (медленно — меньше проскальзывания колёс). */
    public static double turnPower = 0.25;
    /** Сколько поворотов по 180° сделать (результат усредняется). */
    public static int spins = 4;
    /** Пауза после остановки, перед замером, мс. */
    public static long settleMs = 600;

    private static final double MM_PER_INCH = 25.4;

    private DcMotor fl, fr, bl, br;

    @Override
    public void runOpMode() {
        telemetry = PanelsTelemetryJoin.join(telemetry);   // телеметрия и в Panels
        // Моторы напрямую, по физическим сторонам (исходная раскладка): поворот на месте.
        fl = motor("fl", DcMotorSimple.Direction.REVERSE);
        bl = motor("bl", DcMotorSimple.Direction.REVERSE);
        fr = motor("fr", DcMotorSimple.Direction.FORWARD);
        br = motor("br", DcMotorSimple.Direction.FORWARD);

        PinpointConstants base = Constants.localizerConstants;
        PinpointConstants zeroOffsets = new PinpointConstants()
                .hardwareMapName(base.hardwareMapName)
                .encoderResolution(base.encoderResolution)
                .forwardEncoderDirection(base.forwardEncoderDirection)
                .strafeEncoderDirection(base.strafeEncoderDirection)
                .distanceUnit(DistanceUnit.MM)
                .forwardPodY(0)
                .strafePodX(0);
        PinpointLocalizer localizer = new PinpointLocalizer(hardwareMap, zeroOffsets);

        telemetry.addLine("Робот будет крутиться на месте " + spins + " раз по 180°.");
        telemetry.addLine("Освободи место вокруг, нажми Start и не трогай робота.");
        telemetry.addData("Сейчас в Constants (" + base.distanceUnit + ")", "forwardPodY=%.1f  strafePodX=%.1f",
                base.forwardPodY, base.strafePodX);
        telemetry.update();
        waitForStart();

        double sumX = 0, sumY = 0;
        int done = 0;

        for (int i = 0; i < spins && opModeIsActive(); i++) {
            localizer.setPose(new Pose(0, 0, 0));
            localizer.update();
            double previousHeading = localizer.getPose().getHeading();
            double turned = 0;

            // Крутимся, пока не повернём на 180°
            setTurn(turnPower);
            while (opModeIsActive() && Math.abs(turned) < Math.PI) {
                localizer.update();
                double heading = localizer.getPose().getHeading();
                turned += AngleUnit.normalizeRadians(heading - previousHeading);
                previousHeading = heading;

                telemetry.addData("Поворот", "%d из %d", i + 1, spins);
                telemetry.addData("Угол", "%.1f°", Math.toDegrees(turned));
                telemetry.update();
            }
            setTurn(0);
            sleep(settleMs);
            localizer.update();

            Pose pose = localizer.getPose();
            double theta = pose.getHeading();   // итоговый угол (≈ 180°), от него и считаем
            double[] p = trackedPoint(pose.getX(), pose.getY(), theta);
            // Как в старом Pedro PinpointTuner: x-офсет = p.y, y-офсет = p.x
            sumX += p[1];
            sumY += p[0];
            done++;
        }
        setTurn(0);

        if (done == 0) return;
        double xMm = sumX / done * MM_PER_INCH;
        double yMm = sumY / done * MM_PER_INCH;

        while (opModeIsActive()) {
            telemetry.addLine("ГОТОВО. Пришли эти числа:");
            telemetry.addData("forwardPodY (мм)", "%.1f", xMm);
            telemetry.addData("strafePodX (мм)", "%.1f", yMm);
            telemetry.addData("Сейчас в Constants (" + base.distanceUnit + ")", "forwardPodY=%.1f  strafePodX=%.1f",
                    base.forwardPodY, base.strafePodX);
            telemetry.addData("Поворотов", done);
            telemetry.update();
        }
    }

    /**
     * Точка, которую Pinpoint отслеживает при нулевых офсетах, в координатах робота.
     * Робот крутится вокруг центра: смещение d = (R(θ) − I)·p  →  p = (R(θ) − I)⁻¹·d.
     */
    private static double[] trackedPoint(double dx, double dy, double theta) {
        double c = Math.cos(theta) - 1, s = Math.sin(theta);
        double det = c * c + s * s;
        return new double[]{(c * dx + s * dy) / det, (-s * dx + c * dy) / det};
    }

    private DcMotor motor(String name, DcMotorSimple.Direction direction) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(direction);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }

    /** Поворот на месте: левая сторона назад, правая вперёд. */
    private void setTurn(double power) {
        fl.setPower(-power);
        bl.setPower(-power);
        fr.setPower(power);
        br.setPower(power);
    }
}
