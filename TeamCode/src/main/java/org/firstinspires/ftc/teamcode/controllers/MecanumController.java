package org.firstinspires.ftc.teamcode.controllers;

public final class MecanumController {
    private MecanumController() {}

    // Direita, frente e rotação anti-horária. Ordem FL, FR, BL, BR.
    public static void inverse(double right, double forward, double ccw, double[] wheels) {
        wheels[0] = forward + right - ccw;
        wheels[1] = forward - right + ccw;
        wheels[2] = forward - right - ccw;
        wheels[3] = forward + right + ccw;
        normalize(wheels);
    }

    public static void normalize(double[] wheels) {
        double scale = 1;
        for (double power : wheels) scale = Math.max(scale, Math.abs(power));
        for (int i = 0; i < wheels.length; i++) wheels[i] /= scale;
    }

    public static double forward(double[] w) { return (w[0] + w[1] + w[2] + w[3]) / 4; }
    public static double right(double[] w) { return (w[0] - w[1] - w[2] + w[3]) / 4; }
    public static double ccw(double[] w) { return (-w[0] + w[1] - w[2] + w[3]) / 4; }
}
