package org.firstinspires.ftc.teamcode.localization;

import java.util.Arrays;
import org.firstinspires.ftc.teamcode.constants.LocalizationConstants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

// EKF de três estados: X, Y (cm) e heading (rad). Os encoders e a IMU entram
// uma vez como incrementos locais; só uma pose absoluta independente corrige o estado.
public final class KalmanFilter {
    private final double[] state = new double[3];
    private final double[][] p = new double[3][3];
    private final double[][] f = new double[3][3];
    private final double[][] g = new double[3][3];
    private final double[][] tmp = new double[3][3];
    private final double[][] result = new double[3][3];

    public void reset(Pose2D pose) {
        state[0] = pose.getX();
        state[1] = pose.getY();
        state[2] = pose.getHeadingRadians();
        for (int i = 0; i < 3; i++) {
            Arrays.fill(p[i], 0);
            p[i][i] = square(LocalizationConstants.INITIAL_STD[i]);
        }
    }

    public void predict(double forward, double left, double turn, double dt) {
        double midpoint = state[2] + turn / 2;
        double c = Math.cos(midpoint);
        double s = Math.sin(midpoint);
        double dx = c * forward - s * left;
        double dy = s * forward + c * left;
        state[0] += dx;
        state[1] += dy;
        state[2] = MathUtils.wrapRadians(state[2] + turn);

        f[0][0] = f[1][1] = f[2][2] = 1;
        f[0][2] = -dy;
        f[1][2] = dx;
        g[0][0] = c;
        g[0][1] = -s;
        g[1][0] = s;
        g[1][1] = c;
        g[0][2] = -dy / 2;
        g[1][2] = dx / 2;
        g[2][2] = 1;
        propagate(f, p);
        double distance = Math.hypot(forward, left);
        for (int k = 0; k < 3; k++) {
            double motion = k == 2 ? Math.abs(turn) : distance;
            double variance = square(LocalizationConstants.PROCESS_STD[k]) * dt
                + square(LocalizationConstants.MOVEMENT_STD[k]) * motion;
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) result[i][j] += g[i][k] * variance * g[j][k];
            }
        }
        storeCovariance();
    }

    public boolean correct(VisionMeasurement measurement) {
        double[] error = {
            measurement.pose.getX() - state[0],
            measurement.pose.getY() - state[1],
            MathUtils.wrapRadians(measurement.pose.getHeadingRadians() - state[2])
        };
        double[] r = {
            square(measurement.positionStdCm), square(measurement.positionStdCm),
            square(measurement.headingStdRadians)
        };
        double[][] l = new double[3][3];
        // S = P + R, H = I. Cholesky resolve Sx = b sem inversão explícita.
        for (int i = 0; i < 3; i++) {
            if (!Double.isFinite(error[i]) || !Double.isFinite(r[i]) || r[i] <= 0) return false;
            for (int j = 0; j <= i; j++) {
                double value = p[i][j] + (i == j ? r[i] : 0);
                for (int k = 0; k < j; k++) value -= l[i][k] * l[j][k];
                if (i == j && !(value > 1e-12)) return false;
                l[i][j] = i == j ? Math.sqrt(value) : value / l[j][j];
            }
        }

        double[] weighted = solve(l, error);
        double distanceSquared = 0;
        for (int i = 0; i < 3; i++) distanceSquared += error[i] * weighted[i];
        if (!Double.isFinite(distanceSquared) || distanceSquared < 0
                || distanceSquared > LocalizationConstants.MAHALANOBIS_SQUARED) return false;

        double[][] k = new double[3][];
        double[][] a = new double[3][3];
        for (int i = 0; i < 3; i++) {
            k[i] = solve(l, p[i]);
            for (int j = 0; j < 3; j++) {
                state[i] += k[i][j] * error[j];
                a[i][j] = (i == j ? 1 : 0) - k[i][j];
            }
        }
        state[2] = MathUtils.wrapRadians(state[2]);
        // Forma de Joseph: mantém simetria e estabilidade sob arredondamento.
        propagate(a, p);
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                for (int column = 0; column < 3; column++) {
                    result[i][j] += k[i][column] * r[column] * k[j][column];
                }
            }
        }
        storeCovariance();
        return true;
    }

    private void propagate(double[][] a, double[][] covariance) {
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                tmp[i][j] = 0;
                for (int k = 0; k < 3; k++) tmp[i][j] += a[i][k] * covariance[k][j];
            }
        }
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                result[i][j] = 0;
                for (int k = 0; k < 3; k++) result[i][j] += tmp[i][k] * a[j][k];
            }
        }
    }

    private void storeCovariance() {
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) p[i][j] = (result[i][j] + result[j][i]) / 2;
        }
    }

    private static double[] solve(double[][] l, double[] b) {
        double[] x = b.clone();
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < i; j++) x[i] -= l[i][j] * x[j];
            x[i] /= l[i][i];
        }
        for (int i = 2; i >= 0; i--) {
            for (int j = i + 1; j < 3; j++) x[i] -= l[j][i] * x[j];
            x[i] /= l[i][i];
        }
        return x;
    }

    void save(double[] snapshot) {
        System.arraycopy(state, 0, snapshot, 0, 3);
        for (int i = 0; i < 3; i++) System.arraycopy(p[i], 0, snapshot, 3 + 3 * i, 3);
    }

    void restore(double[] snapshot) {
        System.arraycopy(snapshot, 0, state, 0, 3);
        for (int i = 0; i < 3; i++) System.arraycopy(snapshot, 3 + 3 * i, p[i], 0, 3);
    }

    public Pose2D pose() { return new Pose2D(state[0], state[1], Math.toDegrees(state[2])); }
    public double headingRadians() { return state[2]; }
    public double std(int axis) { return Math.sqrt(p[axis][axis]); }

    private static double square(double value) { return value * value; }
}
