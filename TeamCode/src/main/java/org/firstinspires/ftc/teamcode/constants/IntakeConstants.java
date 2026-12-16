package org.firstinspires.ftc.teamcode.constants;

import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;

public final class IntakeConstants {
    private IntakeConstants() {}

    public static final String FIRST_MOTOR = "intakeMotor";
    public static final String SECOND_MOTOR = "intakeMotor2"; // CONFIRMAR HardwareMap
    public static final Direction FIRST_DIRECTION = Direction.FORWARD;
    public static final Direction SECOND_DIRECTION = Direction.FORWARD; // CONFIRMAR APÓS MONTAGEM
    public static final double FIRST_INTAKE = 1.0;
    public static final double SECOND_INTAKE = 1.0;
    public static final double FIRST_REVERSE = -0.65;
    public static final double SECOND_REVERSE = -0.65;
    public static final double SCORING_FEED = 0.65; // CALIBRAR NO ROBÔ REAL
    public static final double REVERSE_LIMIT_SECONDS = 2.0;
    public static final int BIOBUZZ_CONTROL_LIMIT = 4; // G407. Contagem manual pelo piloto.
}
