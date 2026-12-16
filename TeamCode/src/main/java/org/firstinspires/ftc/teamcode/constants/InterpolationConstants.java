package org.firstinspires.ftc.teamcode.constants;

public final class InterpolationConstants {
    private InterpolationConstants() {}

    // Preencher somente com medições validadas {distância em cm, referência em RPM}.
    public static final double[][] EXPERIMENTAL_POINTS = {};
    public static final double ENTRY_MIN_RPM = 0;
    public static final double ENTRY_MAX_RPM = 6000;
    public static final double ENTRY_START_RPM = ShooterConstants.FIXED_RPM;
    public static final double ENTRY_STEP_RPM = 25;
    public static final int MAX_SAMPLES = 200;
    public static final long TELEMETRY_PERIOD_NS = 200_000_000;
}
