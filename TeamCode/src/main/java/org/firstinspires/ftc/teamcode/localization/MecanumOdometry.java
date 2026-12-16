package org.firstinspires.ftc.teamcode.localization;

import java.util.function.DoubleSupplier;
import java.util.function.IntUnaryOperator;
import org.firstinspires.ftc.teamcode.constants.DriveConstants;
import org.firstinspires.ftc.teamcode.constants.LocalizationConstants;
import org.firstinspires.ftc.teamcode.controllers.MecanumController;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

// Uma leitura de cada roda e do yaw por ciclo. X/Y em cm, heading em graus nas poses.
public final class MecanumOdometry {
    private final IntUnaryOperator encoder;
    private final DoubleSupplier yaw;
    private final int[] previous = new int[4];
    private final double[] distances = new double[4];
    private final Pose2D pose = new Pose2D(0, 0, 0);
    private long lastTime;
    private double lastYaw;
    private double yawOffset;
    private boolean hasYaw, referenced;
    private double forward, left, turn, dt, vx, vy, omega;

    public MecanumOdometry(IntUnaryOperator encoder, DoubleSupplier yaw) {
        this.encoder = encoder;
        this.yaw = yaw;
    }

    public void reset(Pose2D initial, long now) {
        pose.set(initial.getX(), initial.getY(), initial.getHeadingDegrees());
        for (int i = 0; i < previous.length; i++) previous[i] = encoder.applyAsInt(i);
        hasYaw = false;
        referenced = false;
        lastTime = now;
        zeroMotion();
    }

    public boolean update(long now) {
        for (int i = 0; i < previous.length; i++) {
            int position = encoder.applyAsInt(i);
            distances[i] = (position - previous[i]) * DriveConstants.CM_PER_TICK;
            previous[i] = position;
        }
        double angle = yaw.getAsDouble();
        dt = (now - lastTime) * 1e-9;
        lastTime = now;
        zeroMotion();
        double yawChange = hasYaw ? MathUtils.wrapRadians(angle - lastYaw) : 0;
        boolean firstYaw = !hasYaw;
        hasYaw = Double.isFinite(angle);
        lastYaw = angle;
        if (!hasYaw || dt <= 0 || dt > LocalizationConstants.MAX_SAMPLE_GAP_SECONDS) return false;
        for (double distance : distances) {
            if (Math.abs(distance) > LocalizationConstants.MAX_WHEEL_CM_S * dt
                    + DriveConstants.CM_PER_TICK) return false;
        }
        if (Math.abs(Math.toDegrees(yawChange)) > LocalizationConstants.MAX_YAW_DEG_S * dt + 1) {
            return false;
        }
        if (!referenced) {
            yawOffset = MathUtils.wrapRadians(pose.getHeadingRadians() - angle);
            referenced = true;
        }

        double delta = MathUtils.wrapRadians(angle + yawOffset - pose.getHeadingRadians());
        if (firstYaw) {
            // Recupera o heading absoluto após uma interrupção, sem inferir translação perdida.
            turn = delta;
            pose.set(pose.getX(), pose.getY(), Math.toDegrees(MathUtils.wrapRadians(angle + yawOffset)));
            return true;
        }

        forward = MecanumController.forward(distances) * LocalizationConstants.FORWARD_SCALE;
        left = -MecanumController.right(distances) * LocalizationConstants.RIGHT_SCALE;
        turn = delta;
        double midpoint = pose.getHeadingRadians() + delta * 0.5;
        double dx = Math.cos(midpoint) * forward - Math.sin(midpoint) * left;
        double dy = Math.sin(midpoint) * forward + Math.cos(midpoint) * left;
        pose.set(pose.getX() + dx, pose.getY() + dy,
            Math.toDegrees(MathUtils.wrapRadians(pose.getHeadingRadians() + delta)));
        vx = dx / dt;
        vy = dy / dt;
        omega = yawChange / dt;
        return true;
    }

    public void invalidate() {
        hasYaw = false;
        zeroMotion();
    }

    private void zeroMotion() { forward = left = turn = vx = vy = omega = 0; }

    public double forward() { return forward; }
    public double left() { return left; }
    public double turn() { return turn; }
    public double dt() { return dt; }
    public double vx() { return vx; }
    public double vy() { return vy; }
    public double omega() { return omega; }

    public double getHeadingRadians() { return pose.getHeadingRadians(); }

    public Pose2D getPose() { return new Pose2D(pose.getX(), pose.getY(), pose.getHeadingDegrees()); }
}
