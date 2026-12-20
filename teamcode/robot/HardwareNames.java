package org.firstinspires.ftc.teamcode.robot;

/**
 * Имена устройств из конфигурации Driver Hub — все в одном месте.
 * Имена моторов базы и одометрии лежат в pedroPathing/Constants.java.
 */
public final class HardwareNames {
    private HardwareNames() {
    }

    // Интейк
    public static final String INTAKE_MOTOR = "intake";       // Control Hub motor 0
    public static final String TRANSFER_MOTOR = "transfer";   // Expansion Hub motor 3

    // Шутер
    public static final String SHOOTER_MOTOR_1 = "l_shooter"; // Expansion Hub motor 0
    public static final String SHOOTER_MOTOR_2 = "r_shooter"; // Control Hub motor 3

    // Гейт (блокер перед шутером)
    public static final String GATE_SERVO = "stopper";        // Control Hub servo 2

    // Пушбэк
    public static final String PUSH_ARM_SERVO = "pushback";   // Expansion Hub servo 1

    // Турель
    public static final String TURRET_SERVO_1 = "turret1";    // Control Hub servo 0
    public static final String TURRET_SERVO_2 = "turret2";    // Control Hub servo 1

    // Limelight (архив)
    public static final String LIMELIGHT = "limelight";
}