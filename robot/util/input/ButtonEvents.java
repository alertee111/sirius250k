package org.firstinspires.ftc.teamcode.robot.util.input;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.util.ElapsedTime;

import dev.nextftc.bindings.Button;

/**
 * Чего нет в биндингах NextFTC «из коробки»: короткое нажатие и долгое удержание на одной кнопке.
 *
 * <pre>
 * ButtonEvents.clickOrHold(Gamepads.gamepad1().rightBumper(), robot::toggleShooter, robot::killShooter);
 * </pre>
 *
 * Работает через колбэки кнопки, поэтому в OpMode должен быть BindingsComponent.
 */
@Configurable
public final class ButtonEvents {
    /** Сколько держать, чтобы считалось удержанием, мс. */
    public static double longPressMs = 400;

    private ButtonEvents() {
    }

    /** onPress — сразу при нажатии; onHold — один раз, если кнопку продержали longPressMs. */
    public static void pressAndHold(Button button, Runnable onPress, Runnable onHold) {
        ElapsedTime timer = new ElapsedTime();
        boolean[] holdFired = {false};
        button.whenBecomesTrue(() -> {
            timer.reset();
            holdFired[0] = false;
            onPress.run();
        });
        button.whenTrue(() -> {
            if (!holdFired[0] && timer.milliseconds() >= longPressMs) {
                holdFired[0] = true;
                onHold.run();
            }
        });
    }
}
