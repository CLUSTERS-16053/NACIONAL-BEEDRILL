package org.firstinspires.ftc.teamcode.localization;

import org.firstinspires.ftc.teamcode.constants.LocalizationConstants;

// O histórico permite corrigir na captura e reproduzir os incrementos posteriores.
public final class PoseEstimator {
    private static final class Sample {
        final double[] snapshot = new double[12];
        long time;
        double forward, left, turn, dt;
    }

    private final KalmanFilter filter = new KalmanFilter();
    private final Sample[] history = new Sample[LocalizationConstants.HISTORY_SAMPLES];
    private int head, size, rejected;
    private long lastObservation, lastCorrection;

    public PoseEstimator() {
        for (int i = 0; i < history.length; i++) history[i] = new Sample();
    }

    public void reset(Pose2D initial, long now) {
        filter.reset(initial);
        head = size = rejected = 0;
        lastObservation = lastCorrection = 0;
        predict(now, 0, 0, 0, 0);
    }

    public void predict(long time, double forward, double left, double turn, double dt) {
        filter.predict(forward, left, turn, dt);
        Sample sample = history[head];
        sample.time = time;
        sample.forward = forward;
        sample.left = left;
        sample.turn = turn;
        sample.dt = dt;
        filter.save(sample.snapshot);
        head = (head + 1) % history.length;
        size = Math.min(size + 1, history.length);
    }

    public void invalidateHistory(long now) {
        size = 0;
        // Passo de incerteza adicional ao perder parte da trajetória.
        predict(now, 0, 0, 0, LocalizationConstants.MAX_SAMPLE_GAP_SECONDS);
    }

    public boolean correct(VisionMeasurement measurement, long now) {
        long capture = measurement.captureNanoTime;
        if (capture <= lastObservation) return false;
        lastObservation = capture;
        if (capture > now || (now - capture) * 1e-9 > LocalizationConstants.MAX_VISION_AGE_SECONDS) {
            rejected++;
            return false;
        }

        int oldest = (head - size + history.length) % history.length;
        int best = -1;
        long closest = Long.MAX_VALUE;
        for (int i = 0; i < size; i++) {
            Sample sample = history[(oldest + i) % history.length];
            long error = Math.abs(sample.time - capture);
            if (error < closest) {
                closest = error;
                best = i;
            }
        }
        if (best < 0 || capture < history[oldest].time
                || closest * 1e-9 > LocalizationConstants.MAX_HISTORY_MATCH_SECONDS) {
            rejected++;
            return false;
        }

        Sample matched = history[(oldest + best) % history.length];
        filter.restore(matched.snapshot);
        if (!filter.correct(measurement)) {
            filter.restore(history[(head - 1 + history.length) % history.length].snapshot);
            rejected++;
            return false;
        }
        filter.save(matched.snapshot);
        for (int i = best + 1; i < size; i++) {
            Sample sample = history[(oldest + i) % history.length];
            filter.predict(sample.forward, sample.left, sample.turn, sample.dt);
            filter.save(sample.snapshot);
        }
        lastCorrection = now;
        return true;
    }

    public Pose2D pose() { return filter.pose(); }
    public double headingRadians() { return filter.headingRadians(); }
    public double std(int axis) { return filter.std(axis); }
    public int rejected() { return rejected; }
    public long lastCorrection() { return lastCorrection; }
}
