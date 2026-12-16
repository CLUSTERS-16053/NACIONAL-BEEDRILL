package org.firstinspires.ftc.teamcode.constants;

public final class VisionConstants {
    private VisionConstants() {}

    public enum Mount { UNCONFIRMED, CHASSIS, TURRET }

    public static final String CAMERA_NAME = "Webcam 1"; // CONFIRMAR HardwareMap
    public static final int WIDTH = 640;
    public static final int HEIGHT = 480;
    public static final float DECIMATION = 2.0f;

    // C270 em 640x480, referência do SDK. Calibrar a unidade instalada para uso métrico.
    public static final boolean OVERRIDE_INTRINSICS = false;
    public static final double FX = 822.317, FY = 822.317, CX = 319.495, CY = 242.502;

    // CALIBRAR. Direita, frente, cima (cm) e yaw/pitch/roll de montagem do FTC SDK.
    // Para TURRET, medir câmera em relação ao pivô, no referencial que gira com ele.
    public static final Mount MOUNT = Mount.UNCONFIRMED;
    public static final double CAMERA_RIGHT_CM = Double.NaN;
    public static final double CAMERA_FORWARD_CM = Double.NaN;
    public static final double CAMERA_UP_CM = Double.NaN;
    public static final double CAMERA_YAW_DEG = Double.NaN;
    public static final double CAMERA_PITCH_DEG = Double.NaN;
    public static final double CAMERA_ROLL_DEG = Double.NaN;
    public static final double PIVOT_RIGHT_CM = Double.NaN;
    public static final double PIVOT_FORWARD_CM = Double.NaN;
    public static final double TURRET_ZERO_YAW_DEG = Double.NaN; // CCW relativo ao chassi
    public static final double TURRET_YAW_SIGN = 1; // CONFIRMAR sentido da referência mecânica

    // Manual BIOBUZZ TU13, §9.9. Tag36h11 individual, borda preta de 3,25 pol.
    public static final int BIOBUZZ_FIRST_ID = 30;
    public static final int BIOBUZZ_LAST_ID = 45;
    public static final double BIOBUZZ_TAG_INCHES = 3.25;

    // VALORES PROVISÓRIOS. Ajustar com dados de distância e iluminação.
    public static final double MIN_DECISION_MARGIN = 35.0;
    public static final double MIN_RANGE_CM = 15;
    public static final double MAX_RANGE_CM = 250;
    public static final double MAX_RELATIVE_AGE_SECONDS = 0.25;
    public static final double BASE_POSITION_STD_CM = 4;
    public static final double BASE_HEADING_STD_DEG = 4;
    public static final double RANGE_NOISE_PER_METER_SQUARED = 0.35;
    public static final double MAX_GLOBAL_ABS_PITCH_ROLL_DEG = 15;
    public static final double MAX_GLOBAL_ABS_Z_CM = 18;
    public static final double GLOBAL_BOUNDARY_MARGIN_CM = 20;

    // Somente âncoras imóveis permitidas e medidas. Coordenadas no referencial ArenaConstants.
    // Nunca cadastrar IDs de células. Quatérnio normalizado na ordem w,x,y,z do FTC SDK.
    public static final FixedTag[] FIXED_TAGS = {};

    public static final class FixedTag {
        public final int id;
        public final double sizeCm;
        public final float x, y, z, w, qx, qy, qz;

        public FixedTag(int id, double sizeCm, float x, float y, float z, float w,
                float qx, float qy, float qz) {
            this.id = id;
            this.sizeCm = sizeCm;
            this.x = x;
            this.y = y;
            this.z = z;
            this.w = w;
            this.qx = qx;
            this.qy = qy;
            this.qz = qz;
        }
    }

    public static boolean isBioBuzzTag(int id) {
        return id >= BIOBUZZ_FIRST_ID && id <= BIOBUZZ_LAST_ID;
    }

    public static boolean mountCalibrated() {
        return MOUNT != Mount.UNCONFIRMED && Double.isFinite(CAMERA_RIGHT_CM)
            && Double.isFinite(CAMERA_FORWARD_CM) && Double.isFinite(CAMERA_UP_CM)
            && Double.isFinite(CAMERA_YAW_DEG) && Double.isFinite(CAMERA_PITCH_DEG)
            && Double.isFinite(CAMERA_ROLL_DEG)
            && (MOUNT == Mount.CHASSIS || Double.isFinite(PIVOT_RIGHT_CM)
                && Double.isFinite(PIVOT_FORWARD_CM) && Double.isFinite(TURRET_ZERO_YAW_DEG)
                && Math.abs(TURRET_YAW_SIGN) == 1);
    }
}
