package org.firstinspires.ftc.teamcode.constants;

import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

public final class TurretConstants {
    private TurretConstants() {}

    public static final String MOTOR_NAME = "Turret";
    // Encoder físico independente conectado à entrada de encoder da porta Turret.
    // Se estiver em outra porta já configurada, informe aqui o nome dessa porta.
    public static final String ENCODER_PORT_NAME = "Turret";
    public static final Direction MOTOR_DIRECTION = Direction.FORWARD; // CONFIRMAR
    public static final double ENCODER_SIGN = 1; // CONFIRMAR: ticks crescem com ângulo mecânico
    public static final double TICKS_PER_REVOLUTION = 28.0 * (68.0 / 13.0);
    public static final double STEP_DEGREES = 90;
    public static final double MIN_ANGLE = 0;
    public static final double MAX_ANGLE = 359;
    public static final double SAFE_MARGIN_DEG = 10;
    // CALIBRAR NO ROBÔ REAL. Ângulo da marca física usada para consentimento no INIT.
    public static final double REFERENCE_MARK_DEG = Double.NaN;
    public static final double MOTOR_POWER = 0.30;
    public static final double APPROACH_GAIN = 0.012;
    public static final double ANGLE_TOLERANCE = 3.0;
    public static final double TIMEOUT_SECONDS = 5.0;
    public static final double STALL_SECONDS = 0.50;
    public static final int WRONG_DIRECTION_TICKS = 3;
    public static final double MAX_SPEED_DEG_S = 600;
    public static final double MAX_CAPTURE_MATCH_SECONDS = 0.065;
}
