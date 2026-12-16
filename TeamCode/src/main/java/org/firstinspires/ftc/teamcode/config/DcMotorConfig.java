package org.firstinspires.ftc.teamcode.config;

// Bibliotecas e dependências necessárias para o funcionamento das configurações
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

// Classe utilitária responsável por padronizar a configuração
// dos diferentes tipos de motores utilizados no robô.
public final class DcMotorConfig {

    private DcMotorConfig() {}

    // Configura um motor de movimento livre, como o intake.
    // Utiliza FLOAT ao parar e não utiliza o encoder para controle de velocidade.
    public static void configureFreeMotor(
        DcMotorEx motor,
        DcMotorSimple.Direction direction
    ) {
        configureMotor(
            motor,
            direction,
            DcMotor.ZeroPowerBehavior.FLOAT,
            DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );
    }

    // Configura um motor do drivetrain.
    // Utiliza BRAKE para ajudar o robô a parar e manter maior controle
    // quando não há potência aplicada aos motores.
    public static void configureDriveMotor(
        DcMotorEx motor,
        DcMotorSimple.Direction direction
    ) {
        configureMotor(
            motor,
            direction,
            DcMotor.ZeroPowerBehavior.BRAKE,
            DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );
    }

    // Configura um motor que utiliza o encoder como referência de movimento.
    // RUN_USING_ENCODER permite utilizar a leitura do encoder,
    // mas não realiza controle automático de posição por conta própria.
    public static void configurePositionMotor(
        DcMotorEx motor,
        DcMotorSimple.Direction direction
    ) {
        configureMotor(
            motor,
            direction,
            DcMotor.ZeroPowerBehavior.BRAKE,
            DcMotor.RunMode.RUN_USING_ENCODER
        );
    }

    // Configura um motor do tipo flywheel, como o shooter.
    // Utiliza o encoder e os ganhos PIDF para controlar a velocidade do motor.
    public static void configureFlyWheelMotor(
        DcMotorEx motor,
        DcMotorSimple.Direction direction,
        PIDConfig pidConfig
    ) {
        configureMotor(
            motor,
            direction,
            DcMotor.ZeroPowerBehavior.FLOAT,
            DcMotor.RunMode.RUN_USING_ENCODER
        );

        // Aplica os ganhos PIDF somente quando uma configuração é fornecida
        if (pidConfig != null) {
            motor.setVelocityPIDFCoefficients(
                pidConfig.kP,
                pidConfig.kI,
                pidConfig.kD,
                pidConfig.kF
            );
        }
    }

    // Aplica as configurações comuns utilizadas pelos diferentes tipos de motor
    private static void configureMotor(
        DcMotorEx motor,
        DcMotorSimple.Direction direction,
        DcMotor.ZeroPowerBehavior zeroPowerBehavior,
        DcMotor.RunMode runMode
    ) {
        motor.setDirection(direction);
        motor.setZeroPowerBehavior(zeroPowerBehavior);
        motor.setMode(runMode);
    }
}
