package org.firstinspires.ftc.teamcode.Commands.intake;

import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.teamcode.Subsystems.IntakeSubsystem;

public class IntakeCommand {

    private final IntakeSubsystem intake;

    private boolean lastAuto = false;
    private boolean lastReset = false;

    public IntakeCommand(IntakeSubsystem intake) {
        this.intake = intake;
    }

    // Compatibilidad directa con llamadas actuales sin gamepad
    public void execute(
            boolean autoButton,
            boolean feedButton,
            boolean manualIntakeButton,
            boolean resetButton) {
        execute(autoButton, feedButton, manualIntakeButton, resetButton, null, null);
    }

    // Sobrecarga con vibracion en gamepad1 y/o gamepad2
    public void execute(
            boolean autoButton,
            boolean feedButton,
            boolean manualIntakeButton,
            boolean resetButton,
            Gamepad gamepad1,
            Gamepad gamepad2) {

        // ACTIVAR/DESACTIVAR AUTO INTAKE
        if (autoButton && !lastAuto) {
            intake.toggleAutoIntake();
        }
        lastAuto = autoButton;

        // REINICIAR CONTADOR
        if (resetButton && !lastReset) {
            intake.resetCount();
        }
        lastReset = resetButton;

        // ACTUALIZAR MOTORES, SENSORES Y GATE
        intake.update(
                autoButton,
                manualIntakeButton,
                feedButton,
                resetButton
        );

        // VIBRAR CONTROLES AL DETECTAR PIEZA ABAJO
        if (intake.consumeBottomBallTrigger()) {
            if (gamepad1 != null) {
                gamepad1.rumble(1.0, 1.0, 180);
            }
            if (gamepad2 != null) {
                gamepad2.rumble(1.0, 1.0, 180);
            }
        }
    }

    public void stop() {
        intake.stop();
    }
}