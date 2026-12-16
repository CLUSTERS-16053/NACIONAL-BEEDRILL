package org.firstinspires.ftc.teamcode.utils;

import java.util.Arrays;
import java.util.OptionalDouble;

public final class LinearInterpolation {
    private final double[] x;
    private final double[] y;

    public LinearInterpolation(double[][] points) {
        if (points == null || points.length < 2) {
            throw new IllegalArgumentException("São necessários pelo menos dois pontos");
        }
        x = new double[points.length];
        y = new double[points.length];
        for (int i = 0; i < points.length; i++) {
            double[] point = points[i];
            if (point == null || point.length != 2 || !Double.isFinite(point[0])
                    || !Double.isFinite(point[1])) {
                throw new IllegalArgumentException("Par experimental inválido no índice " + i);
            }
            if (i > 0 && !(point[0] > x[i - 1])) {
                throw new IllegalArgumentException("Entradas devem crescer estritamente: índice " + i);
            }
            x[i] = point[0] == 0 ? 0 : point[0];
            y[i] = point[1];
        }
    }

    public OptionalDouble interpolate(double input) {
        if (!Double.isFinite(input) || input < x[0] || input > x[x.length - 1]) {
            return OptionalDouble.empty();
        }
        int index = Arrays.binarySearch(x, input == 0 ? 0 : input);
        if (index >= 0) return OptionalDouble.of(y[index]);
        int high = -index - 1;
        int low = high - 1;
        double span = x[high] - x[low];
        double fraction = Double.isFinite(span) ? (input - x[low]) / span
            : (input / 2 - x[low] / 2) / (x[high] / 2 - x[low] / 2);
        double value = y[low] + fraction * (y[high] - y[low]);
        if (!Double.isFinite(value)) value = (1 - fraction) * y[low] + fraction * y[high];
        return OptionalDouble.of(value);
    }
}
