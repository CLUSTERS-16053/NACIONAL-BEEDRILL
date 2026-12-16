package org.firstinspires.ftc.teamcode.constants;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

public final class DriveConstants {
    private DriveConstants() {}

    // Ordem compartilhada pelo acionamento e pela odometria: FL, FR, BL, BR.
    public static final String[] MOTOR_NAMES = {"frontLeft", "frontRight", "backLeft", "backRight"};
    public static final Direction[] MOTOR_DIRECTIONS = {
        Direction.FORWARD, Direction.REVERSE, Direction.FORWARD, Direction.REVERSE
    };
    public static final String IMU_NAME = "imu";
    public static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
        RevHubOrientationOnRobot.LogoFacingDirection.UP;
    public static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
        RevHubOrientationOnRobot.UsbFacingDirection.LEFT;

    // CONFIRMAR APÓS MONTAGEM.
    public static final double WHEEL_DIAMETER_CM = 7.5;
    public static final double MOTOR_TICKS_PER_REV = 28.0;
    public static final double GEAR_RATIO = 15.0;
    public static final double CM_PER_TICK =
        Math.PI * WHEEL_DIAMETER_CM / (MOTOR_TICKS_PER_REV * GEAR_RATIO);
    public static final double LATERAL_DRIVE_SCALE = 1.0;

    // CALIBRAR NO ROBÔ REAL. Taxas dadas em frações de saída por segundo.
    public static final double TRANSLATION_DEADZONE = 0.08;
    public static final double TRANSLATION_EXPONENT = 1.65;
    public static final double TRANSLATION_ACCEL = 3.0;
    public static final double TRANSLATION_DECEL = 5.0;
    public static final double ROTATION_ACCEL = 4.0;
    public static final double ROTATION_DECEL = 7.0;
    public static final double PRECISION_SCALE = 0.40;
    public static final double HEADING_STICK_DEADBAND = 0.15;
    public static final double HEADING_KP = 0.019; // por grau
    public static final double HEADING_KD = 0.0008; // por grau/s, provisório
    public static final double DERIVATIVE_FILTER_SECONDS = 0.06;
    public static final double HEADING_TOLERANCE_DEG = 1.0;
    public static final double HEADING_RATE_TOLERANCE_DEG_S = 5.0;
    public static final double MAX_ROTATION_POWER = 0.55;
    public static final double MIN_ROTATION_POWER = 0.07;
    public static final double MAX_LOOP_GAP_SECONDS = 0.25;
    public static final double[] SNAP_HEADINGS_DEG = {0, -90, 180, 90};

    // Experimentos independentes. Valores zero mantêm o feedforward desabilitado.
    public static final boolean WHEEL_VELOCITY_CONTROL = false;
    public static final boolean WHEEL_FEEDFORWARD = false;
    public static final boolean VOLTAGE_COMPENSATION = false;
    public static final boolean SLIP_MONITOR = false;
    public static final double WHEEL_MAX_TICKS_PER_SECOND = 0.0; // MEDIR
    public static final double WHEEL_KS = 0.0; // potência de atrito estático
    public static final double WHEEL_KV = 0.0; // potência por tick/s
    public static final double WHEEL_KP = 0.0; // potência por tick/s de erro
    public static final double NOMINAL_VOLTAGE = 12.0;
    public static final double MIN_COMPENSATION_VOLTAGE = 9.0;
    public static final double ROTATION_RADIUS_CM = 0.0; // MEIA distância entre eixos + MEIA bitola
    public static final double SLIP_YAW_RESIDUAL_DEG_S = 25.0;
}
