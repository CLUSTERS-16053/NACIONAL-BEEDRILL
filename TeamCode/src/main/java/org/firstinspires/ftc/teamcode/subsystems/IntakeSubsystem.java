package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.config.DcMotorConfig;
import org.firstinspires.ftc.teamcode.constants.IntakeConstants;

public final class IntakeSubsystem extends SubsystemBase {
    public enum State { OFF, INTAKING, REVERSING, FEEDING, FAULT }

    private DcMotorEx first, second;
    private State state = State.OFF;
    private long reverseStart;
    private double firstPower, secondPower;
    private String fault = "";

    public IntakeSubsystem(HardwareMap map) {
        try {
            first = map.get(DcMotorEx.class, IntakeConstants.FIRST_MOTOR);
            first.setPower(0);
            second = map.get(DcMotorEx.class, IntakeConstants.SECOND_MOTOR);
            second.setPower(0);
            DcMotorConfig.configureFreeMotor(first, IntakeConstants.FIRST_DIRECTION);
            DcMotorConfig.configureFreeMotor(second, IntakeConstants.SECOND_DIRECTION);
        } catch (RuntimeException e) {
            fail("Inicialização: " + e.getMessage());
        }
    }

    public void toggleIntake() {
        if (state == State.FAULT) return;
        if (state == State.OFF) {
            set(State.INTAKING, IntakeConstants.FIRST_INTAKE, IntakeConstants.SECOND_INTAKE);
        } else {
            stop();
        }
    }

    public void toggleReverse() {
        if (state == State.FAULT) return;
        if (state == State.REVERSING) {
            stop();
        } else {
            stop();
            if (state != State.FAULT) {
                reverseStart = System.nanoTime();
                set(State.REVERSING, IntakeConstants.FIRST_REVERSE, IntakeConstants.SECOND_REVERSE);
            }
        }
    }

    public void feed() {
        if (state == State.OFF) set(State.FEEDING, 0, IntakeConstants.SCORING_FEED);
    }

    @Override
    public void periodic() {
        if (state == State.REVERSING && (System.nanoTime() - reverseStart) * 1e-9
                >= IntakeConstants.REVERSE_LIMIT_SECONDS) stop();
    }

    private void set(State next, double stage1, double stage2) {
        try {
            first.setPower(stage1);
            second.setPower(stage2);
            firstPower = stage1;
            secondPower = stage2;
            state = next;
        } catch (RuntimeException e) {
            fail("Acionamento: " + e.getMessage());
        }
    }

    private void fail(String reason) {
        fault = reason;
        state = State.FAULT;
        stop();
    }

    public void stop() {
        firstPower = secondPower = 0;
        if (state != State.FAULT) state = State.OFF;
        stopMotor(first);
        stopMotor(second);
    }

    private void stopMotor(DcMotorEx motor) {
        if (motor == null) return;
        try {
            motor.setPower(0);
        } catch (RuntimeException e) {
            fault = "Parada do intake: " + e.getMessage();
            state = State.FAULT;
        }
    }

    public State state() { return state; }
    public String fault() { return fault; }
    public double firstPower() { return firstPower; }
    public double secondPower() { return secondPower; }
}
