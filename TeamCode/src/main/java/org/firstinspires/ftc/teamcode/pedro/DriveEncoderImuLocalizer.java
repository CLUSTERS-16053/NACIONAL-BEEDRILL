package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.localization.Localizer;
import com.pedropathing.localization.MotionState;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Twist;
import com.pedropathing.math.Velocity;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

public final class DriveEncoderImuLocalizer implements Localizer {

    private final DcMotorEx fl;
    private final DcMotorEx fr;
    private final DcMotorEx bl;
    private final DcMotorEx br;

    private final IMU imu;

    private int lastFL;
    private int lastFR;
    private int lastBL;
    private int lastBR;

    private long lastTime;

    private double lastYaw;
    private double totalHeading;

    private Pose currentPose = Pose.zero();
    private MotionState currentState = MotionState.zero();


    // =========================================================
    // CONSTRUTOR
    // =========================================================

    public DriveEncoderImuLocalizer(HardwareMap hardwareMap) {

        fl = hardwareMap.get(DcMotorEx.class, "frontLeft");
        fr = hardwareMap.get(DcMotorEx.class, "frontRight");
        bl = hardwareMap.get(DcMotorEx.class, "backLeft");
        br = hardwareMap.get(DcMotorEx.class, "backRight");


        // =====================================================
        // DIREÇÕES DOS MOTORES
        // =====================================================
        //
        // Devem ser iguais às usadas no MecanumConfig.
        //

        configure(
                fl,
                DcMotorSimple.Direction.REVERSE
        );

        configure(
                bl,
                DcMotorSimple.Direction.REVERSE
        );

        configure(
                fr,
                DcMotorSimple.Direction.FORWARD
        );

        configure(
                br,
                DcMotorSimple.Direction.FORWARD
        );


        // =====================================================
        // IMU
        // =====================================================

        imu = hardwareMap.get(IMU.class, "imu");


        /*
         * IMPORTANTE:
         *
         * Essa orientação precisa representar a posição REAL
         * do Control Hub no robô.
         *
         * Neste caso:
         *
         * Logo do REV apontando PARA CIMA
         * USB apontando PARA A ESQUERDA
         */

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(

                        RevHubOrientationOnRobot
                                .LogoFacingDirection
                                .UP,

                        RevHubOrientationOnRobot
                                .UsbFacingDirection
                                .LEFT
                )
        );


        boolean initialized = imu.initialize(parameters);

        if (!initialized) {

            throw new IllegalStateException(
                    "Falha ao inicializar a IMU"
            );
        }


        // =====================================================
        // BASE INICIAL
        // =====================================================

        captureBaseline();
    }


    // =========================================================
    // CONFIGURAÇÃO DO MOTOR
    // =========================================================

    private static void configure(
            DcMotorEx motor,
            DcMotorSimple.Direction direction
    ) {

        motor.setPower(0);

        motor.setDirection(direction);

        motor.setMode(
                DcMotor.RunMode.RUN_WITHOUT_ENCODER
        );
    }


    // =========================================================
    // LEITURA DO YAW
    // =========================================================

    private double readYaw() {

        double yaw =
                imu.getRobotYawPitchRollAngles()
                        .getYaw(AngleUnit.RADIANS);


        if (
                Double.isNaN(yaw)
                        ||
                        Double.isInfinite(yaw)
        ) {

            throw new IllegalStateException(
                    "Leitura inválida da IMU"
            );
        }


        return yaw;
    }


    // =========================================================
    // CAPTURAR BASE
    // =========================================================

    private void captureBaseline() {

        lastFL = fl.getCurrentPosition();
        lastFR = fr.getCurrentPosition();
        lastBL = bl.getCurrentPosition();
        lastBR = br.getCurrentPosition();

        lastYaw = readYaw();

        lastTime = System.nanoTime();


        currentState =
                MotionState.ofVelocity(
                        currentPose,
                        Velocity.zero()
                );
    }


    // =========================================================
    // UPDATE
    // =========================================================

    @Override
    public void update() {

        // -----------------------------------------------------
        // ENCODERS ATUAIS
        // -----------------------------------------------------

        int nowFL = fl.getCurrentPosition();
        int nowFR = fr.getCurrentPosition();
        int nowBL = bl.getCurrentPosition();
        int nowBR = br.getCurrentPosition();


        // -----------------------------------------------------
        // IMU ATUAL
        // -----------------------------------------------------

        double nowYaw = readYaw();

        long nowTime = System.nanoTime();


        // -----------------------------------------------------
        // DELTA DOS ENCODERS
        // -----------------------------------------------------

        double dFL = nowFL - lastFL;
        double dFR = nowFR - lastFR;
        double dBL = nowBL - lastBL;
        double dBR = nowBR - lastBR;


        // =====================================================
        // MOVIMENTO PARA FRENTE
        // =====================================================
        //
        // Convenção Pedro:
        //
        // +X = FRENTE
        //
        // Esperado ao andar reto:
        //
        // FL +
        // FR +
        // BL +
        // BR +
        //

        double forward =
                (
                        dFL
                                + dFR
                                + dBL
                                + dBR
                )
                        * 0.25
                        * Constants.FORWARD_INCHES_PER_TICK;


        // =====================================================
        // MOVIMENTO LATERAL
        // =====================================================
        //
        // Convenção Pedro:
        //
        // +Y = ESQUERDA
        //
        // ESTA É A CORREÇÃO IMPORTANTE.
        //
        // Antes estava:
        //
        // -FL + FR -BL + BR
        //
        // Isso misturava rotação com movimento lateral.
        //
        // Correto:
        //
        // -FL + FR +BL -BR
        //

        double left =
                (
                        -dFL
                                + dFR
                                + dBL
                                - dBR
                )
                        * 0.25
                        * Constants.LATERAL_INCHES_PER_TICK;


        // =====================================================
        // HEADING PELO IMU
        // =====================================================
        //
        // +Heading = ANTI-HORÁRIO
        //
        // atan2 mantém o delta correto quando o IMU passa
        // de +180 para -180 graus.
        //

        double rawDeltaYaw =
                nowYaw - lastYaw;


        double dh =
                Math.atan2(
                        Math.sin(rawDeltaYaw),
                        Math.cos(rawDeltaYaw)
                );


        // =====================================================
        // ATUALIZAÇÃO DA POSE
        // =====================================================

        Pose previousPose = currentPose;


        currentPose =
                previousPose.exp(
                        new Twist(
                                forward,
                                left,
                                dh
                        )
                );


        // Heading contínuo, podendo passar de 360 graus.
        totalHeading += dh;


        // =====================================================
        // VELOCIDADE
        // =====================================================

        double dt =
                (nowTime - lastTime)
                        * 0.000000001;


        Velocity velocity;


        if (dt > 0.000001) {

            velocity =
                    new Velocity(

                            (
                                    currentPose.x()
                                            - previousPose.x()
                            ) / dt,

                            (
                                    currentPose.y()
                                            - previousPose.y()
                            ) / dt,

                            dh / dt
                    );

        } else {

            velocity = Velocity.zero();
        }


        // =====================================================
        // MOTION STATE
        // =====================================================

        currentState =
                MotionState.ofVelocity(
                        currentPose,
                        velocity
                );


        // =====================================================
        // SALVAR VALORES PARA PRÓXIMO LOOP
        // =====================================================

        lastFL = nowFL;
        lastFR = nowFR;
        lastBL = nowBL;
        lastBR = nowBR;


        lastYaw = nowYaw;

        lastTime = nowTime;
    }


    // =========================================================
    // STATE
    // =========================================================

    @Override
    public MotionState state() {

        return currentState;
    }


    // =========================================================
    // SET POSE
    // =========================================================

    @Override
    public void setPose(Pose pose) {

        currentPose = pose;

        captureBaseline();
    }


    // =========================================================
    // RESET
    // =========================================================

    @Override
    public void reset() {

        totalHeading = 0;

        currentPose = Pose.zero();

        captureBaseline();
    }


    // =========================================================
    // HEADING TOTAL
    // =========================================================

    public double getTotalHeading() {

        return totalHeading;
    }
}