package org.firstinspires.ftc.teamcode.robot.opmodes.tests;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.ftc.drivetrains.MecanumConstants;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.robot.util.telemetry.PanelsTelemetryJoin;

/**
 * Проверка каждого колеса базы по одному (берёт имена и направления из Constants.driveConstants).
 *   △ (Y) — только leftFront
 *   ○ (B) — только rightFront
 *   ✕ (A) — только leftRear
 *   □ (X) — только rightRear
 *   R1    — все 4 вместе вперёд
 * Подними робота над полом, нажми каждую кнопку и проверь: крутится СВОЁ колесо и ВПЕРЁД.
 */
@Configurable
@TeleOp(name = "DriveMotorTest", group = "!1Tests")
public class DriveMotorTest extends OpMode {
    public static double power = 0.3;

    private DcMotorEx fl, fr, bl, br;

    private DcMotorEx initMotor(String name, DcMotorSimple.Direction dir) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setDirection(dir);
        return m;
    }

    @Override
    public void init() {
        telemetry = PanelsTelemetryJoin.join(telemetry);
        MecanumConstants c = Constants.driveConstants;
        fl = initMotor(c.leftFrontMotorName, c.leftFrontMotorDirection);
        fr = initMotor(c.rightFrontMotorName, c.rightFrontMotorDirection);
        bl = initMotor(c.leftRearMotorName, c.leftRearMotorDirection);
        br = initMotor(c.rightRearMotorName, c.rightRearMotorDirection);
    }

    @Override
    public void loop() {
        boolean all = gamepad1.right_bumper;
        fl.setPower((all || gamepad1.y) ? power : 0);
        fr.setPower((all || gamepad1.b) ? power : 0);
        bl.setPower((all || gamepad1.a) ? power : 0);
        br.setPower((all || gamepad1.x) ? power : 0);

        MecanumConstants c = Constants.driveConstants;
        telemetry.addLine("Держи: △ leftFront   ○ rightFront   ✕ leftRear   □ rightRear   R1 все 4");
        telemetry.addLine("Подними робота: на каждую кнопку должно крутиться СВОЁ колесо и ВПЕРЁД.");
        telemetry.addData("△ leftFront  (" + c.leftFrontMotorName + ")", "%s  %.2f", c.leftFrontMotorDirection, fl.getPower());
        telemetry.addData("○ rightFront (" + c.rightFrontMotorName + ")", "%s  %.2f", c.rightFrontMotorDirection, fr.getPower());
        telemetry.addData("✕ leftRear   (" + c.leftRearMotorName + ")", "%s  %.2f", c.leftRearMotorDirection, bl.getPower());
        telemetry.addData("□ rightRear  (" + c.rightRearMotorName + ")", "%s  %.2f", c.rightRearMotorDirection, br.getPower());
        telemetry.update();
    }
}
