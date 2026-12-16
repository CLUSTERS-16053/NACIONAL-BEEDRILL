package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.config.DcMotorConfig;
import org.firstinspires.ftc.teamcode.constants.TurretConstants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

public final class TurretSubsystem extends SubsystemBase {
    public enum State { UNREFERENCED, READY, MOVING, FAULT }

    private static final int SAMPLES = 128;
    private final long[] sampleTime = new long[SAMPLES];
    private final double[] sampleAngle = new double[SAMPLES];
    private DcMotorEx motor, encoder;
    private State state = State.UNREFERENCED;
    private int ticks, referenceTicks, historyHead, historySize, direction;
    private long previousTime, moveStart, lastProgress;
    private double physicalAngle = Double.NaN;
    private double target = Double.NaN;
    private double bestError;
    private String fault = "";

    public TurretSubsystem(HardwareMap map) {
        try {
            motor = map.get(DcMotorEx.class, TurretConstants.MOTOR_NAME);
            motor.setPower(0);
            encoder = map.get(DcMotorEx.class, TurretConstants.ENCODER_PORT_NAME);
            DcMotorConfig.configureDriveMotor(motor, TurretConstants.MOTOR_DIRECTION);
            if (!(TurretConstants.TICKS_PER_REVOLUTION > 0)
                    || Math.abs(TurretConstants.ENCODER_SIGN) != 1 || safeMin() >= safeMax()) {
                fail("Configuração mecânica inválida");
            }
        } catch (RuntimeException e) {
            fail("Inicialização: " + e.getMessage());
        }
    }

    // Executado apenas após confirmação da marca física durante INIT.
    public boolean confirmReference() {
        double mark = TurretConstants.REFERENCE_MARK_DEG;
        if (state != State.UNREFERENCED || !Double.isFinite(mark)
                || mark < safeMin() || mark > safeMax()) return false;
        try {
            referenceTicks = encoder.getCurrentPosition();
            ticks = referenceTicks;
            physicalAngle = target = mark;
            previousTime = System.nanoTime();
            historyHead = historySize = 0;
            state = State.READY;
            return true;
        } catch (RuntimeException e) {
            fail("Referência: " + e.getMessage());
            return false;
        }
    }

    public void sample(long now) {
        if (encoder == null || state == State.FAULT) return;
        try {
            int newTicks = encoder.getCurrentPosition();
            int delta = newTicks - ticks;
            ticks = newTicks;
            if (state == State.UNREFERENCED) return;
            double elapsed = (now - previousTime) * 1e-9;
            previousTime = now;
            if (Math.abs(degrees(delta)) > TurretConstants.MAX_SPEED_DEG_S * elapsed
                    + TurretConstants.ANGLE_TOLERANCE) {
                fail("Salto incompatível do encoder");
                return;
            }

            physicalAngle = TurretConstants.REFERENCE_MARK_DEG + degrees(ticks - referenceTicks);
            if (physicalAngle < safeMin() || physicalAngle > safeMax()) {
                fail("Margem de proteção do cabo atingida");
                return;
            }

            sampleTime[historyHead] = now;
            sampleAngle[historyHead] = physicalAngle;
            historyHead = (historyHead + 1) % SAMPLES;
            historySize = Math.min(historySize + 1, SAMPLES);
        } catch (RuntimeException e) {
            fail("Leitura do encoder: " + e.getMessage());
        }
    }

    public boolean requestAngle(double angle) {
        if (state != State.READY || !Double.isFinite(angle)
                || angle < safeMin() || angle > safeMax()) return false;
        double error = angle - physicalAngle;
        target = angle;
        if (Math.abs(error) <= TurretConstants.ANGLE_TOLERANCE) return true;

        direction = error > 0 ? 1 : -1;
        bestError = Math.abs(error);
        moveStart = lastProgress = System.nanoTime();
        state = State.MOVING;
        return true;
    }

    public void step(boolean positive) {
        double step = positive ? TurretConstants.STEP_DEGREES : -TurretConstants.STEP_DEGREES;
        requestAngle(MathUtils.clamp(physicalAngle + step, safeMin(), safeMax()));
    }

    @Override
    public void periodic() {
        if (state != State.MOVING) return;
        long now = System.nanoTime();
        double signedError = direction * (target - physicalAngle);
        if (signedError <= TurretConstants.ANGLE_TOLERANCE) {
            stop();
            return;
        }

        double ticksMovedWrongWay = (signedError - bestError) * TurretConstants.TICKS_PER_REVOLUTION / 360;
        if (ticksMovedWrongWay >= TurretConstants.WRONG_DIRECTION_TICKS) {
            fail("Encoder indicou movimento na direção oposta");
            return;
        }
        if (signedError < bestError - 0.5 * Math.abs(degrees(1))) {
            bestError = signedError;
            lastProgress = now;
        }
        if ((now - lastProgress) * 1e-9 >= TurretConstants.STALL_SECONDS
                || (now - moveStart) * 1e-9 >= TurretConstants.TIMEOUT_SECONDS) {
            fail("Movimento travado ou tempo excedido");
            return;
        }
        try {
            motor.setPower(direction * Math.min(TurretConstants.MOTOR_POWER,
                signedError * TurretConstants.APPROACH_GAIN));
        } catch (RuntimeException e) {
            fail("Acionamento: " + e.getMessage());
        }
    }

    public double angleAt(long captureTime) {
        if (state == State.FAULT || state == State.UNREFERENCED) return Double.NaN;
        int newer = -1;
        for (int i = 1; i <= historySize; i++) {
            int index = (historyHead - i + SAMPLES) % SAMPLES;
            if (sampleTime[index] == captureTime) return sampleAngle[index];
            if (sampleTime[index] < captureTime) {
                if (newer < 0 || (sampleTime[newer] - sampleTime[index]) * 1e-9
                        > TurretConstants.MAX_CAPTURE_MATCH_SECONDS) return Double.NaN;
                double fraction = (double) (captureTime - sampleTime[index])
                    / (sampleTime[newer] - sampleTime[index]);
                return sampleAngle[index] + fraction * (sampleAngle[newer] - sampleAngle[index]);
            }
            newer = index;
        }
        return Double.NaN;
    }

    private void fail(String reason) {
        fault = reason;
        state = State.FAULT;
        historySize = 0;
        stop();
    }

    public void stop() {
        if (state == State.MOVING) state = State.READY;
        if (motor == null) return;
        try {
            motor.setPower(0);
        } catch (RuntimeException e) {
            fault = "Parada da turret: " + e.getMessage();
            state = State.FAULT;
        }
    }

    private static double degrees(int counts) {
        return TurretConstants.ENCODER_SIGN * counts * 360 / TurretConstants.TICKS_PER_REVOLUTION;
    }

    public static double safeMin() { return TurretConstants.MIN_ANGLE + TurretConstants.SAFE_MARGIN_DEG; }
    public static double safeMax() { return TurretConstants.MAX_ANGLE - TurretConstants.SAFE_MARGIN_DEG; }
    public boolean moving() { return state == State.MOVING; }
    public State state() { return state; }
    public int ticks() { return ticks; }
    public double physicalAngle() { return physicalAngle; }
    public double target() { return target; }
    public String fault() { return fault; }
}
