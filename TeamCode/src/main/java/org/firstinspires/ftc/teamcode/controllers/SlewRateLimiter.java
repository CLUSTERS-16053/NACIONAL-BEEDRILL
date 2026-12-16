package org.firstinspires.ftc.teamcode.controllers;

import org.firstinspires.ftc.teamcode.utils.MathUtils;

public final class SlewRateLimiter {
    private final double acceleration;
    private final double deceleration;
    private double x;
    private double y;

    public SlewRateLimiter(double acceleration, double deceleration) {
        this.acceleration = acceleration;
        this.deceleration = deceleration;
    }

    // Limita o incremento do vetor, inclusive mudanças de direção.
    public void update(double targetX, double targetY, double dt) {
        if (!(dt > 0)) return;
        double speed = Math.hypot(x, y);
        if (x * targetX + y * targetY < 0 && speed > 0) {
            // Em uma inversão, desacelera em direção a zero antes de acelerar.
            double remaining = Math.max(0, speed - deceleration * dt) / speed;
            x *= remaining;
            y *= remaining;
            return;
        }
        double rate = Math.hypot(targetX, targetY) < speed ? deceleration : acceleration;
        double dx = targetX - x;
        double dy = targetY - y;
        double distance = Math.hypot(dx, dy);
        double gain = distance > 0 ? MathUtils.clamp(rate * dt / distance, 0, 1) : 1;
        x += gain * dx;
        y += gain * dy;
    }

    public double x() { return x; }
    public double y() { return y; }

    public void reset() {
        x = 0;
        y = 0;
    }
}
