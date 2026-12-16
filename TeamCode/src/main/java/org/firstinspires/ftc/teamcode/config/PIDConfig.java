package org.firstinspires.ftc.teamcode.config;

// Classe responsável por armazenar os ganhos utilizados em controladores PID/PIDF
public final class PIDConfig {

    // Ganho proporcional
    public final double kP;

    // Ganho integral
    public final double kI;

    // Ganho derivativo
    public final double kD;

    // Ganho feedforward
    public final double kF;

    // Zona utilizada para limitar a atuação do termo integral
    public final double iZone;

    // Construtor completo com todos os parâmetros disponíveis
    public PIDConfig(double kP, double kI, double kD, double kF, double iZone) {
        this.kP = kP;
        this.kI = kI;
        this.kD = kD;
        this.kF = kF;
        this.iZone = iZone;
    }

    // Construtor PIDF sem utilização de iZone
    public PIDConfig(double kP, double kI, double kD, double kF){
        this(kP, kI, kD, kF, 0.0);
    }

    // Construtor PID simples, sem feedforward e sem iZone
    public PIDConfig(double kP, double kI, double kD){
        this(kP, kI, kD, 0.0, 0.0);
    }
}