package org.firstinspires.ftc.teamcode.constants;

import com.arcrobotics.ftclib.gamepad.GamepadKeys.Button;

public final class GamepadConstants {
    private GamepadConstants() {}

    // Mapeamento provisório. G1 controla chassi e seleção de aliança.
    public static final Button DRIVE_FRAME = Button.X;
    public static final Button DRIVE_PRECISION = Button.LEFT_BUMPER;
    public static final Button EMERGENCY_STOP = Button.BACK;
    public static final Button[] SNAP = {Button.DPAD_UP, Button.DPAD_RIGHT, Button.DPAD_DOWN, Button.DPAD_LEFT};
    public static final Button ALLIANCE_RED = Button.B;
    public static final Button ALLIANCE_BLUE = Button.X;

    // G2 controla os mecanismos.
    public static final Button INTAKE = Button.X;
    public static final Button REVERSE = Button.LEFT_BUMPER;
    public static final Button SPIN_UP = Button.Y;
    public static final Button HOLD_TO_SCORE = Button.RIGHT_BUMPER;
    public static final Button TURRET_POSITIVE = Button.A;
    public static final Button TURRET_NEGATIVE = Button.B;
    public static final Button TURRET_CANCEL = Button.DPAD_DOWN;
    public static final Button POLLEN = Button.DPAD_UP;
    public static final Button REFERENCE_CONFIRM = Button.START;
    public static final Button REFERENCE_MODIFIER = Button.BACK;

    // InterpolationTest, gamepad 1.
    public static final Button CALIBRATION_ADD = Button.DPAD_UP;
    public static final Button CALIBRATION_SUBTRACT = Button.DPAD_DOWN;
    public static final Button CALIBRATION_RECORD = Button.A;
}
