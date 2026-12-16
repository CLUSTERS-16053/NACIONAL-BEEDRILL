package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import org.firstinspires.ftc.teamcode.constants.LocalizationConstants;
import org.firstinspires.ftc.teamcode.localization.MecanumOdometry;
import org.firstinspires.ftc.teamcode.localization.Pose2D;
import org.firstinspires.ftc.teamcode.localization.PoseEstimator;
import org.firstinspires.ftc.teamcode.localization.VisionMeasurement;

public final class LocalizationSubsystem extends SubsystemBase {
    public enum Quality { INITIALIZING, LOST, DEGRADED, ODOMETRY, VISION_FUSED }

    private final MecanumOdometry odometry;
    private final PoseEstimator estimator = new PoseEstimator();
    private long timestamp;
    private boolean active, headingValid, lostMotion;
    private double vx, vy;
    private String fault = "";

    public LocalizationSubsystem(MecanumOdometry odometry) { this.odometry = odometry; }

    public void start(Pose2D initial, long now) {
        estimator.reset(initial, now);
        try {
            odometry.reset(initial, now);
            active = true;
        } catch (RuntimeException e) {
            fault = e.getClass().getSimpleName();
        }
    }

    public void update(long now, VisionMeasurement measurement) {
        timestamp = now;
        if (!active) return;
        try {
            headingValid = odometry.update(now);
            fault = headingValid ? "" : "Amostra de odometria inválida";
        } catch (RuntimeException e) {
            odometry.invalidate();
            headingValid = false;
            fault = e.getClass().getSimpleName();
        }
        if (!headingValid) {
            estimator.invalidateHistory(now);
            vx = vy = 0;
            lostMotion = true;
            return;
        }

        estimator.predict(now, odometry.forward(), odometry.left(), odometry.turn(), odometry.dt());
        if (measurement != null && estimator.correct(measurement, now)) {
            lostMotion = false;
        }
        double offset = headingRadians() - odometry.getHeadingRadians();
        vx = Math.cos(offset) * odometry.vx() - Math.sin(offset) * odometry.vy();
        vy = Math.sin(offset) * odometry.vx() + Math.cos(offset) * odometry.vy();
    }

    public Pose2D pose() { return estimator.pose(); }
    public Pose2D rawPose() { return odometry.getPose(); }
    public double headingRadians() { return estimator.headingRadians(); }
    public double omega() { return headingValid ? odometry.omega() : 0; }
    public double vx() { return vx; }
    public double vy() { return vy; }
    public boolean headingValid() { return headingValid; }
    public long timestamp() { return timestamp; }
    public double std(int axis) { return estimator.std(axis); }
    public long lastCorrection() { return estimator.lastCorrection(); }
    public int rejected() { return estimator.rejected(); }
    public String fault() { return fault; }

    public Quality quality() {
        if (!active) return fault.isEmpty() ? Quality.INITIALIZING : Quality.LOST;
        if (!headingValid) return Quality.LOST;
        if (lostMotion || Math.max(std(0), std(1)) > LocalizationConstants.MAX_RELIABLE_POSITION_STD_CM) {
            return Quality.DEGRADED;
        }
        return lastCorrection() > 0 && (timestamp - lastCorrection()) * 1e-9 < 1
            ? Quality.VISION_FUSED : Quality.ODOMETRY;
    }
}
