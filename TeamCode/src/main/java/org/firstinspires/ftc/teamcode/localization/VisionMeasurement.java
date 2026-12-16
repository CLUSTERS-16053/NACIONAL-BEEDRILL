package org.firstinspires.ftc.teamcode.localization;

public final class VisionMeasurement {
    public final long captureNanoTime;
    public final Pose2D pose;
    public final double positionStdCm;
    public final double headingStdRadians;

    public VisionMeasurement(long captureNanoTime, Pose2D pose, double positionStdCm,
            double headingStdRadians) {
        this.captureNanoTime = captureNanoTime;
        this.pose = pose;
        this.positionStdCm = positionStdCm;
        this.headingStdRadians = headingStdRadians;
    }
}
