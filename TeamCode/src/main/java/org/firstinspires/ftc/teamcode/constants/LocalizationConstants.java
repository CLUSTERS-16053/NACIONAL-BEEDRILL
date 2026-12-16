package org.firstinspires.ftc.teamcode.constants;

public final class LocalizationConstants {
    private LocalizationConstants() {}

    // Ganhos dos encoders independentes da compensação lateral do acionamento.
    public static final double FORWARD_SCALE = 1.0;
    public static final double RIGHT_SCALE = 1.0;
    public static final double MAX_WHEEL_CM_S = 320; // CALIBRAR NO ROBÔ REAL
    public static final double MAX_YAW_DEG_S = 720; // CALIBRAR NO ROBÔ REAL
    public static final double MAX_SAMPLE_GAP_SECONDS = 0.30;
    public static final int HISTORY_SAMPLES = 160;
    public static final double MAX_VISION_AGE_SECONDS = 0.22;
    public static final double MAX_HISTORY_MATCH_SECONDS = 0.035;
    public static final double MAHALANOBIS_SQUARED = 11.34; // qui-quadrado, 3 dimensões

    // Desvios padrão iniciais e do processo (cm/rad por raiz de segundo).
    public static final double[] INITIAL_STD = {15, 15, Math.toRadians(8)};
    public static final double[] PROCESS_STD = {2.5, 4.0, Math.toRadians(2)};
    public static final double[] MOVEMENT_STD = {0.15, 0.24, 0.12};
    public static final double MAX_RELIABLE_POSITION_STD_CM = 50;
}
