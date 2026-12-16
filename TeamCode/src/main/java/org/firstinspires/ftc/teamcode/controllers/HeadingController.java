package org.firstinspires.ftc.teamcode.controllers;

import org.firstinspires.ftc.teamcode.constants.DriveConstants;
import org.firstinspires.ftc.teamcode.utils.MathUtils;

public final class HeadingController {
    private double filteredRate;

    public double calculate(double errorDegrees, double rateDegreesPerSecond, double dt) {
        // Derivada sobre a medição evita um pico ao trocar o alvo pelo joystick.
        double alpha = dt / (dt + DriveConstants.DERIVATIVE_FILTER_SECONDS);
        filteredRate += alpha * (rateDegreesPerSecond - filteredRate);
        if (Math.abs(errorDegrees) <= DriveConstants.HEADING_TOLERANCE_DEG
                && Math.abs(filteredRate) <= DriveConstants.HEADING_RATE_TOLERANCE_DEG_S) {
            return 0;
        }

        double output = DriveConstants.HEADING_KP * errorDegrees
            - DriveConstants.HEADING_KD * filteredRate;
        if (Math.abs(errorDegrees) > DriveConstants.HEADING_TOLERANCE_DEG
                && output * errorDegrees > 0) {
            output = Math.copySign(Math.max(DriveConstants.MIN_ROTATION_POWER, Math.abs(output)), output);
        }
        return MathUtils.clamp(output, -DriveConstants.MAX_ROTATION_POWER,
            DriveConstants.MAX_ROTATION_POWER);
    }

    public void reset() { filteredRate = 0; }
}
