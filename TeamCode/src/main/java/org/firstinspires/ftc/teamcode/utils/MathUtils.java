package org.firstinspires.ftc.teamcode.utils;

public final class MathUtils {
    private MathUtils() {}

    public static double clamp(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }

    public static double wrapRadians(double angle) {
        angle %= 2 * Math.PI;
        if (angle >= Math.PI) angle -= 2 * Math.PI;
        if (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }
}
