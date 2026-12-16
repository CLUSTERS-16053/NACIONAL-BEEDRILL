package org.firstinspires.ftc.teamcode.localization;

// Representa a pose atual do robô no campo:
// posição X, posição Y e heading em graus.
public final class Pose2D {

    // Coordenada X da posição do robô no campo
    private double x;

    // Coordenada Y da posição do robô no campo
    private double y;

    // Orientação do robô em graus
    private double headingDegrees;

    // Cria uma pose com posição e orientação definidas
    public Pose2D(
        double x,
        double y,
        double headingDegrees
    ) {
        this.x = x;
        this.y = y;
        this.headingDegrees = headingDegrees;
    }

    // Retorna a coordenada X da pose
    public double getX() {
        return x;
    }

    // Retorna a coordenada Y da pose
    public double getY() {
        return y;
    }

    // Retorna o heading da pose em graus
    public double getHeadingDegrees() {
        return headingDegrees;
    }

    // Retorna o heading convertido para radianos
    public double getHeadingRadians() {
        return Math.toRadians(headingDegrees);
    }

    // Atualiza todos os valores da pose
    public void set(
        double x,
        double y,
        double headingDegrees
    ) {
        this.x = x;
        this.y = y;
        this.headingDegrees = headingDegrees;
    }
}