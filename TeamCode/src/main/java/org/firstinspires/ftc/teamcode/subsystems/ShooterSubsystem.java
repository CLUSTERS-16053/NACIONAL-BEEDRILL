package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.config.DcMotorConfig;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;

public final class ShooterSubsystem extends SubsystemBase {
    public enum State { OFF, SPINNING_UP, READY, SCORING, FAULT }

    private DcMotorEx motor;
    private Servo blocker;
    private boolean calibrated, gateCommanded, gateOpen, spinRequested, sensorValid, reachedSpeed;
    private long spinRequestedAt, spinStarted, speedSince, gateOpenedAt;
    private double measuredRPM = Double.NaN;
    private String fault = "";

    public ShooterSubsystem(HardwareMap map) {
        try {
            motor = map.get(DcMotorEx.class, ShooterConstants.MOTOR_NAME);
            motor.setPower(0);
            DcMotorConfig.configureFlyWheelMotor(motor, ShooterConstants.MOTOR_DIRECTION,
                ShooterConstants.VELOCITY_PID);
            blocker = map.get(Servo.class, ShooterConstants.BLOCKER_SERVO);
            calibrated = valid(ShooterConstants.BLOCKED_POSITION) && valid(ShooterConstants.OPEN_POSITION)
                && ShooterConstants.BLOCKED_POSITION != ShooterConstants.OPEN_POSITION;
            if (!calibrated) fault = "Posições do bloqueador precisam de calibração";
        } catch (RuntimeException e) {
            fail("Inicialização: " + e.getMessage());
        }
    }

    public void toggleSpin() {
        if (spinRequested) stop();
        else startSpin();
    }

    public void startSpin() {
        if (spinRequested || !fault.isEmpty() || !calibrated || !sensorValid) return;
        gateCommanded = true;
        closeGate();
        if (!fault.isEmpty()) return;
        spinRequestedAt = System.nanoTime();
        spinStarted = speedSince = 0;
        reachedSpeed = false;
        spinRequested = true;
    }

    @Override
    public void periodic() {
        if (motor == null || state() == State.FAULT && calibrated) return;
        long now = System.nanoTime();
        try {
            measuredRPM = motor.getVelocity() / ShooterConstants.MOTOR_TICKS_PER_REV * 60;
            sensorValid = Double.isFinite(measuredRPM);
            if (!sensorValid && fault.isEmpty()) {
                fail("Leitura de RPM inválida");
                return;
            }
            if (spinRequested && spinStarted == 0 && (now - spinRequestedAt) * 1e-9
                    >= ShooterConstants.BLOCKER_TRAVEL_SECONDS) {
                motor.setVelocity(ShooterConstants.FIXED_RPM * ShooterConstants.MOTOR_TICKS_PER_REV / 60);
                spinStarted = now;
            }
            if (spinRequested && spinStarted != 0 && Math.abs(ShooterConstants.FIXED_RPM - measuredRPM)
                    <= ShooterConstants.RPM_TOLERANCE) {
                if (speedSince == 0) speedSince = now;
                reachedSpeed |= ready();
            } else {
                speedSince = 0;
            }
            if (spinRequested && spinStarted != 0 && !reachedSpeed && (now - spinStarted) * 1e-9
                    >= ShooterConstants.INITIAL_SPINUP_TIMEOUT_SECONDS) {
                fail("Flywheel não atingiu a faixa de RPM");
            }
            if (gateOpen && !ready()) {
                closeGate();
                if (!fault.isEmpty()) stop();
            }
        } catch (RuntimeException e) {
            sensorValid = false;
            fail("Leitura da flywheel: " + e.getMessage());
        }
    }

    public boolean ready() {
        return spinRequested && sensorValid && fault.isEmpty() && speedSince > 0
            && (System.nanoTime() - speedSince) * 1e-9 >= ShooterConstants.RPM_STABLE_SECONDS;
    }

    public boolean authorizeFeed(boolean authorized) {
        if (!authorized || !ready()) {
            if (gateOpen) {
                closeGate();
                if (!fault.isEmpty()) stop();
            }
            return false;
        }
        if (!gateOpen) {
            try {
                blocker.setPosition(ShooterConstants.OPEN_POSITION);
                gateOpen = true;
                gateOpenedAt = System.nanoTime();
            } catch (RuntimeException e) {
                fail("Abertura do bloqueador: " + e.getMessage());
                return false;
            }
        }
        return (System.nanoTime() - gateOpenedAt) * 1e-9 >= ShooterConstants.BLOCKER_TRAVEL_SECONDS;
    }

    private void fail(String reason) {
        fault = reason;
        stop();
    }

    public void stop() {
        spinRequested = false;
        speedSince = 0;
        closeGate();
        if (motor == null) return;
        try {
            motor.setVelocity(0);
        } catch (RuntimeException e) {
            fault = "Parada de velocidade: " + e.getMessage();
        }
        try {
            motor.setPower(0);
        } catch (RuntimeException e) {
            fault = "Parada de potência: " + e.getMessage();
        }
    }

    private void closeGate() {
        if (!calibrated || !gateCommanded) return;
        try {
            blocker.setPosition(ShooterConstants.BLOCKED_POSITION);
            gateOpen = false;
        } catch (RuntimeException e) {
            fault = "Fechamento do bloqueador: " + e.getMessage();
        }
    }

    private static boolean valid(double position) { return position >= 0 && position <= 1; }

    public State state() {
        if (!fault.isEmpty()) return State.FAULT;
        if (gateOpen) return State.SCORING;
        if (ready()) return State.READY;
        return spinRequested ? State.SPINNING_UP : State.OFF;
    }
    public boolean spinning() { return spinRequested; }
    public double measuredRPM() { return measuredRPM; }
    public double targetRPM() { return spinRequested ? ShooterConstants.FIXED_RPM : 0; }
    public String gateStatus() {
        if (!calibrated) return "Sem calibração";
        if (!gateCommanded) return "Aguardando autorização";
        return gateOpen ? "Aberto ou sem confirmação" : "Comando fechado";
    }
    public boolean sensorValid() { return sensorValid; }
    public String fault() { return fault; }
}
