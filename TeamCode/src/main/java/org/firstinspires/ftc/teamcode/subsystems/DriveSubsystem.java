package org.firstinspires.ftc.teamcode.subsystems;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.config.DcMotorConfig;
import org.firstinspires.ftc.teamcode.constants.DriveConstants;
import org.firstinspires.ftc.teamcode.controllers.HeadingController;
import org.firstinspires.ftc.teamcode.controllers.MecanumController;
import org.firstinspires.ftc.teamcode.controllers.SlewRateLimiter;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

public final class DriveSubsystem extends SubsystemBase {
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final double[] power = new double[4];
    private final double[] wheelSpeed = new double[4];
    private final HeadingController heading = new HeadingController();
    private final SlewRateLimiter translation = new SlewRateLimiter(
        DriveConstants.TRANSLATION_ACCEL, DriveConstants.TRANSLATION_DECEL);
    private final SlewRateLimiter rotation = new SlewRateLimiter(
        DriveConstants.ROTATION_ACCEL, DriveConstants.ROTATION_DECEL);
    private boolean fieldCentric = true;
    private boolean precision, hadHeading, headingCaptured, emergencyStopped;
    private double targetRadians, errorDegrees;
    private boolean slipSuspected;
    private String fault = "";

    public DriveSubsystem(HardwareMap map) {
        try {
            for (int i = 0; i < motors.length; i++) {
                motors[i] = map.get(DcMotorEx.class, DriveConstants.MOTOR_NAMES[i]);
                motors[i].setPower(0);
                DcMotorConfig.configureDriveMotor(motors[i], DriveConstants.MOTOR_DIRECTIONS[i]);
            }
        } catch (RuntimeException e) {
            fault = "Inicialização: " + e.getMessage();
            stop();
        }
    }

    public int encoder(int wheel) { return motors[wheel].getCurrentPosition(); }

    public void setTargetRadians(double angle) {
        if (Double.isFinite(angle)) {
            targetRadians = MathUtils.wrapRadians(angle);
            headingCaptured = true;
        }
    }

    public void toggleFrame() { fieldCentric = !fieldCentric; }
    public void togglePrecision() { precision = !precision; }

    public void drive(double x, double y, double rightX, double rightY, LocalizationSubsystem loc,
            double voltage, double dt) {
        if (emergencyStopped || !fault.isEmpty() || dt > DriveConstants.MAX_LOOP_GAP_SECONDS
                || !(dt > 0) || !Double.isFinite(x) || !Double.isFinite(y)
                || !Double.isFinite(rightX) || !Double.isFinite(rightY)) {
            stop();
            return;
        }

        double yaw = loc.headingRadians();
        boolean valid = loc.headingValid();
        if (valid && !hadHeading && !headingCaptured) setTargetRadians(yaw);
        if (valid && Math.hypot(rightX, rightY) >= DriveConstants.HEADING_STICK_DEADBAND) {
            setTargetRadians(Math.atan2(-rightX, rightY));
        }
        if (!valid) {
            // Com IMU indisponível, permite rotação manual pelo eixo horizontal.
            heading.reset();
            headingCaptured = false;
        }
        if (valid != hadHeading) rotation.reset();
        hadHeading = valid;

        double magnitude = Math.hypot(x, y);
        double deadzone = DriveConstants.TRANSLATION_DEADZONE;
        double scaled = Math.pow(MathUtils.clamp((magnitude - deadzone) / (1 - deadzone), 0, 1),
            DriveConstants.TRANSLATION_EXPONENT);
        double multiplier = magnitude > 0 ? scaled / magnitude : 0;
        double scale = precision ? DriveConstants.PRECISION_SCALE : 1;
        translation.update(x * multiplier * scale, y * multiplier * scale, dt);

        errorDegrees = valid ? Math.toDegrees(MathUtils.wrapRadians(targetRadians - yaw)) : Double.NaN;
        double ccw = valid ? heading.calculate(errorDegrees, Math.toDegrees(loc.omega()), dt)
            : -MathUtils.clamp(rightX, -1, 1) * DriveConstants.MAX_ROTATION_POWER;
        rotation.update(ccw * scale, 0, dt);

        double right = translation.x();
        double forward = translation.y();
        if (fieldCentric && valid) {
            double c = Math.cos(yaw);
            double s = Math.sin(yaw);
            forward = -right * s + forward * c;
            right = right * c + translation.y() * s;
        }
        MecanumController.inverse(right * DriveConstants.LATERAL_DRIVE_SCALE,
            forward, rotation.x(), power);
        applyOutputs(voltage, loc);
    }

    private void applyOutputs(double voltage, LocalizationSubsystem loc) {
        try {
            boolean closedLoop = DriveConstants.WHEEL_VELOCITY_CONTROL
                && DriveConstants.WHEEL_MAX_TICKS_PER_SECOND > 0;
            boolean feedforward = DriveConstants.WHEEL_FEEDFORWARD
                && DriveConstants.WHEEL_MAX_TICKS_PER_SECOND > 0;
            boolean monitor = DriveConstants.SLIP_MONITOR && DriveConstants.ROTATION_RADIUS_CM > 0
                && loc.headingValid();
            if (closedLoop || monitor) {
                for (int i = 0; i < motors.length; i++) {
                    wheelSpeed[i] = motors[i].getVelocity();
                    if (!Double.isFinite(wheelSpeed[i])) throw new IllegalStateException("RPM da roda inválido");
                }
            }
            slipSuspected = monitor && Math.abs(Math.toDegrees(loc.omega()
                - MecanumController.ccw(wheelSpeed) * DriveConstants.CM_PER_TICK
                    / DriveConstants.ROTATION_RADIUS_CM)) > DriveConstants.SLIP_YAW_RESIDUAL_DEG_S;
            for (int i = 0; i < motors.length; i++) {
                if ((closedLoop || feedforward) && Math.abs(power[i]) > 1e-6) {
                    double target = power[i] * DriveConstants.WHEEL_MAX_TICKS_PER_SECOND;
                    if (feedforward) {
                        power[i] = Math.copySign(DriveConstants.WHEEL_KS, target) + DriveConstants.WHEEL_KV * target;
                    }
                    if (closedLoop) power[i] += DriveConstants.WHEEL_KP * (target - wheelSpeed[i]);
                }
                if (DriveConstants.VOLTAGE_COMPENSATION && voltage >= DriveConstants.MIN_COMPENSATION_VOLTAGE) {
                    power[i] *= DriveConstants.NOMINAL_VOLTAGE / voltage;
                }
            }
            MecanumController.normalize(power);
            for (int i = 0; i < motors.length; i++) motors[i].setPower(power[i]);
        } catch (RuntimeException e) {
            fault = "Acionamento: " + e.getMessage();
            stop();
        }
    }

    public void emergencyStop() {
        emergencyStopped = true;
        stop();
    }

    public void stop() {
        translation.reset();
        rotation.reset();
        heading.reset();
        for (int i = 0; i < motors.length; i++) {
            power[i] = 0;
            if (motors[i] == null) continue;
            try {
                motors[i].setPower(0);
            } catch (RuntimeException e) {
                fault = "Parada da roda " + DriveConstants.MOTOR_NAMES[i] + ": " + e.getMessage();
            }
        }
    }

    public String mode() {
        return (precision ? "PRECISION" : "NORMAL") + " / "
            + (fieldCentric && hadHeading ? "FIELD_CENTRIC" : "ROBOT_CENTRIC");
    }
    public double targetDegrees() { return Math.toDegrees(targetRadians); }
    public double errorDegrees() { return errorDegrees; }
    public double power(int wheel) { return power[wheel]; }
    public boolean slipSuspected() { return slipSuspected; }
    public String fault() { return fault; }
}
