package org.firstinspires.ftc.teamcode.constants;

import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import org.firstinspires.ftc.teamcode.config.PIDConfig;

public final class ShooterConstants {
    private ShooterConstants() {}

    public static final String MOTOR_NAME = "shooterMotor";
    public static final Direction MOTOR_DIRECTION = Direction.FORWARD;
    public static final double FIXED_RPM = 2850;
    public static final double MOTOR_TICKS_PER_REV = 28.0;
    public static final double RPM_TOLERANCE = 50.0;

    // PIDF validado pela equipe.
    public static final PIDConfig VELOCITY_PID = new PIDConfig(20.3, 0.0, 0.0, 17.5);

    public static final String BLOCKER_SERVO = "shooterBlocker"; // CONFIRMAR HardwareMap
    // CALIBRAR NO ROBÔ REAL. Posições desconhecidas inibem a flywheel e a alimentação.
    public static final double BLOCKED_POSITION = Double.NaN;
    public static final double OPEN_POSITION = Double.NaN;
    public static final double RPM_STABLE_SECONDS = 0.15;
    public static final double INITIAL_SPINUP_TIMEOUT_SECONDS = 4.0;
    public static final double SCORE_HOLD_LIMIT_SECONDS = 2.0;
    public static final double BLOCKER_TRAVEL_SECONDS = 0.20; // CALIBRAR NO ROBÔ REAL
}
