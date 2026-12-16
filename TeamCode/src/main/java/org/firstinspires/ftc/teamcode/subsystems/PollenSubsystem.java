package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.teamcode.constants.PollenConstants;

public final class PollenSubsystem extends SubsystemBase {
    public enum State { RETRACTED, DEPLOYED }

    private Servo left, right;
    private State state;
    private boolean outputsTouched;
    private String fault = "";

    public PollenSubsystem(HardwareMap map) {
        try {
            left = map.get(Servo.class, PollenConstants.LEFT_SERVO);
            right = map.get(Servo.class, PollenConstants.RIGHT_SERVO);
            if (!valid(PollenConstants.LEFT_RETRACTED) || !valid(PollenConstants.RIGHT_RETRACTED)
                    || !valid(PollenConstants.LEFT_DEPLOYED) || !valid(PollenConstants.RIGHT_DEPLOYED)
                    || PollenConstants.LEFT_RETRACTED == PollenConstants.LEFT_DEPLOYED
                    || PollenConstants.RIGHT_RETRACTED == PollenConstants.RIGHT_DEPLOYED) {
                fault = "Posições da garra precisam de calibração";
            }
        } catch (RuntimeException e) {
            fault = "Inicialização: " + e.getMessage();
        }
    }

    public void toggle() {
        if (!fault.isEmpty()) return;
        State next = state == State.RETRACTED ? State.DEPLOYED : State.RETRACTED;
        try {
            outputsTouched = true;
            left.setPosition(next == State.RETRACTED ? PollenConstants.LEFT_RETRACTED : PollenConstants.LEFT_DEPLOYED);
            right.setPosition(next == State.RETRACTED ? PollenConstants.RIGHT_RETRACTED : PollenConstants.RIGHT_DEPLOYED);
            state = next;
        } catch (RuntimeException e) {
            fault = "Acionamento: " + e.getMessage();
            stop();
        }
    }

    public void stop() {
        if (!outputsTouched) return;
        disableIfSupported(left);
        disableIfSupported(right);
        outputsTouched = false;
        state = null;
    }

    private void disableIfSupported(Servo servo) {
        if (!(servo instanceof ServoImplEx)) return;
        try {
            ((ServoImplEx) servo).setPwmDisable();
        } catch (RuntimeException e) {
            fault = "PWM da garra: " + e.getMessage();
        }
    }

    private static boolean valid(double position) { return position >= 0 && position <= 1; }

    public String status() { return state == null ? "Aguardando comando" : state.name(); }
    public double leftTarget() {
        return state == null ? Double.NaN
            : state == State.RETRACTED ? PollenConstants.LEFT_RETRACTED : PollenConstants.LEFT_DEPLOYED;
    }
    public double rightTarget() {
        return state == null ? Double.NaN
            : state == State.RETRACTED ? PollenConstants.RIGHT_RETRACTED : PollenConstants.RIGHT_DEPLOYED;
    }
    public String fault() { return fault; }
}
