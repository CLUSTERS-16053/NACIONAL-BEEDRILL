package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public final class Constants {

    private Constants() {}


    // =========================================================
    // DADOS DO ROBÔ
    // =========================================================

    public static final double TICKS_POR_VOLTA_RODA = 420.0;
    public static final double DIAMETRO_RODA_MM = 75.00;

    public static final double MASSA_KG = 6.5;

    public static final double LARGURA_CM = 35.0;
    public static final double COMPRIMENTO_CM = 25.5;


    // =========================================================
    // PID + FEEDFORWARD DO HEADING
    // =========================================================

    public static double HEADING_KP = 0.0;
    public static double HEADING_KI = 0.0;
    public static double HEADING_KD = 0.0;
    public static double HEADING_KF = 0.0;


    // =========================================================
    // CONVERSÃO DOS ENCODERS
    // =========================================================

    public static final double INCHES_PER_TICK =
            Math.PI
                    * (DIAMETRO_RODA_MM / 25.4)
                    / TICKS_POR_VOLTA_RODA;


    public static double FORWARD_INCHES_PER_TICK =
            -INCHES_PER_TICK * 0.872;


    public static double LATERAL_INCHES_PER_TICK =
            INCHES_PER_TICK;


    // =========================================================
    // MECANUM
    // =========================================================

    public static final MecanumConfig drivetrainConfig =
            new MecanumConfig(c -> {

                c.frontLeftName.set("frontLeft");
                c.backLeftName.set("backLeft");

                c.frontRightName.set("frontRight");
                c.backRightName.set("backRight");


                c.frontLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE
                );

                c.backLeftDirection.set(
                        DcMotorSimple.Direction.REVERSE
                );

                c.frontRightDirection.set(
                        DcMotorSimple.Direction.FORWARD
                );

                c.backRightDirection.set(
                        DcMotorSimple.Direction.FORWARD
                );


                c.manualBrakeMode.set(true);
            });


    // =========================================================
    // FORESIGHT
    // =========================================================

    public static final ForesightConfig foresightConfig =
            new ForesightConfig(c -> {


                // =================================================
                // TRANSLACAO PARA FRENTE
                // =================================================

                Controller primaryTranslationalForward =
                        Controller.proportional(
                                0.02
                        );


                Controller secondaryTranslationalForward =
                        Controller.proportional(
                                0.02
                        );


                c.forwardTranslational.set(

                        Controller
                                .piecewise(
                                        secondaryTranslationalForward
                                )
                                .put(
                                        2.5,
                                        primaryTranslationalForward
                                )
                );


                // =================================================
                // TRANSLACAO LATERAL
                // =================================================

                Controller primaryTranslationalLateral =
                        Controller.proportional(
                                0.02
                        );

                 
                Controller secondaryTranslationalLateral =
                        Controller.proportional(
                                0.02
                        );


                c.strafeTranslational.set(

                        Controller
                                .piecewise(
                                        secondaryTranslationalLateral
                                )
                                .put(
                                        2.5,
                                        primaryTranslationalLateral
                                )
                );


                // =================================================
                // FEEDFORWARD DO DRIVE
                // =================================================

                c.coast.set(

                        Controller.proportionalFeedforward(
                                0.010978350889324107
                        )
                );


                c.brake.set(

                        Controller.proportionalFeedforward(
                                0.008731598255925491
                        )
                );


                // =================================================
                // HEADING PID + STATIC FEEDFORWARD
                // =================================================

                Controller headingPID =
                        Controller.pid(
                                HEADING_KP,
                                HEADING_KI,
                                HEADING_KD
                        );


                Controller headingStaticFeedforward =
                        Controller.staticFeedforward(
                                HEADING_KF
                        );


                Controller headingPIDF =
                        headingPID.plus(
                                headingStaticFeedforward
                        );


                c.headingFeedback.set(
                        headingPIDF
                );


                // =================================================
                // FRENAGEM ANGULAR
                // =================================================

                c.headingBrakeCoefficients.set(

                        Vector2D.cartesian(
                                0.05642143125655298,
                                0.0063829525363003695
                        )
                );


                // =================================================
                // FRENAGEM LINEAR
                // =================================================

                c.linearBrakeCoefficients.set(

                        Matrix.diag(
                                0.10605894992901523,
                                0.08719146175596092
                        )
                );


                c.quadraticBrakeCoefficients.set(

                        Matrix.diag(
                                0.0014663966976606565,
                                0.0013837064502458813
                        )
                );


                // =================================================
                // VELOCIDADES
                // =================================================

                c.maxAchievableForwardVelocity.set(
                        72.72923108818539
                );


                c.maxAchievableStrafeVelocity.set(
                        52.34323936525474
                );


                // =================================================
                // VELOCIDADE MÁXIMA DO PATH
                // =================================================
                //
                // Unidade: polegadas por segundo.
                //
                // 20 = lento
                // 30 = médio
                // 40 = rápido
                // 50 = mais rápido
                //
                // =================================================

                c.maxVelocityConstraint.set(
                        80.0
                );


                // =================================================
                // DESACELERAÇÃO NATURAL
                // =================================================

                c.naturalForwardDeceleration.set(
                        85.01144677379789
                );


                c.naturalStrafeDeceleration.set(
                        104.49787535782846
                );


                // =================================================
                // COMPORTAMENTO DO FOLLOWER
                // =================================================

                c.headingDriveRatio.set(
                        0.5
                );


                c.brakeAtEnd.set(
                        true
                );


                c.translationalDeviationTolerance.set(
                        2.5
                );


                c.headingDeviationTolerance.set(
                        Math.toRadians(
                                11.25
                        )
                );


                c.cosineScale.set(
                        false
                );


                // =================================================
                // FINAL DO PATH
                // =================================================

                c.parametricTConstraint.set(
                        0.025
                );


                c.velocityConstraint.set(
                        0.1
                );


                c.translationalConstraint.set(
                        0.1
                );


                c.headingConstraint.set(
                        Math.toRadians(
                                3.0
                        )
                );


                c.timeoutConstraint.set(
                        500.0
                );
            });


    // =========================================================
    // CRIAR FOLLOWER
    // =========================================================

    public static Follower create(
            HardwareMap hardwareMap
    ) {

        Mecanum drivetrain =
                new Mecanum(
                        hardwareMap,
                        drivetrainConfig
                );


        DriveEncoderImuLocalizer localizer =
                new DriveEncoderImuLocalizer(
                        hardwareMap
                );


        return new Follower(

                localizer,

                drivetrain,

                new Foresight(
                        foresightConfig
                )
        );
    }
}

