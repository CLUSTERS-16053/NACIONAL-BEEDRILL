package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import static com.pedropathing.api.Paths.line;

@Autonomous(
        name = "Pedro - So Frente",
        group = "Pedro"
)
public class DavidPathing extends LinearOpMode {

    private static final PoseFactory p = PoseFactory.degrees();

    // =========================================================
    // POSICOES
    // =========================================================

    private static final Pose INICIO =
            criarPosicaoCm(
                    0,
                    0,
                    0
            );

    // Vai 50 cm para frente
    private static final Pose FRENTE =
            criarPosicaoCm(
                    -50,
                    30,
                    0
            );


    private static final double TEMPO_LIMITE = 8.0;

    private Follower follower;

    // =========================================================
    // CONVERTER CM PARA POLEGADAS
    // =========================================================

    private static Pose criarPosicaoCm(
            double xCm,
            double yCm,
            double graus
    ) {

        return p.of(
                xCm / 2.54,
                yCm / 2.54,
                graus
        );
    }

    // =========================================================
    // AUTONOMO
    // =========================================================

    @Override
    public void runOpMode() throws InterruptedException {

        try {

            // Cria o Pedro
            follower = Constants.create(
                    hardwareMap
            );


            // Diz onde o robô começa
            follower.setPose(
                    INICIO
            );


            // Atualiza enquanto espera START
            while (
                    !isStarted()
                            &&
                            !isStopRequested()
            ) {

                follower.update();

                Pose atual =
                        follower.pose();


                telemetry.addLine(
                        "PEDRO PRONTO - TESTE RETO"
                );

                telemetry.addData(
                        "X (cm)",
                        "%.2f",
                        atual.x() * 2.54
                );

                telemetry.addData(
                        "Y (cm)",
                        "%.2f",
                        atual.y() * 2.54
                );

                telemetry.addData(
                        "Heading",
                        "%.2f",
                        Math.toDegrees(
                                atual.heading()
                        )
                );

                telemetry.update();

                sleep(20);
            }


            if (isStopRequested()) {
                return;
            }


            // =================================================
            // CRIA O CAMINHO RETO
            // =================================================

            Path caminho =
                    line(
                            INICIO,
                            FRENTE
                    )
                            .linear(
                                    INICIO,
                                    FRENTE
                            );

            // =================================================
            // COMECA A SEGUIR
            // =================================================

            follower.follow(
                    caminho
            );


            ElapsedTime timer =
                    new ElapsedTime();

            timer.reset();


            // =================================================
            // LOOP
            // =================================================

            while (
                    opModeIsActive()
                            &&
                            follower.isBusy()
                            &&
                            timer.seconds() < TEMPO_LIMITE
            ) {

                follower.update();


                Pose atual =
                        follower.pose();


                telemetry.addLine(
                        "INDO PARA FRENTE"
                );


                telemetry.addData(
                        "X Atual (cm)",
                        "%.2f",
                        atual.x() * 2.54
                );


                telemetry.addData(
                        "Y Atual (cm)",
                        "%.2f",
                        atual.y() * 2.54
                );


                telemetry.addData(
                        "Heading",
                        "%.2f",
                        Math.toDegrees(
                                atual.heading()
                        )
                );


                telemetry.addData(
                        "Busy",
                        follower.isBusy()
                );


                telemetry.update();

                idle();
            }


            follower.stop();


            // =================================================
            // RESULTADO FINAL
            // =================================================

            while (opModeIsActive()) {

                follower.update();

                Pose atual =
                        follower.pose();


                telemetry.addLine(
                        "TESTE FINALIZADO"
                );


                telemetry.addData(
                        "X Final (cm)",
                        "%.2f",
                        atual.x() * 2.54
                );


                telemetry.addData(
                        "Y Final (cm)",
                        "%.2f",
                        atual.y() * 2.54
                );


                telemetry.addData(
                        "Heading Final",
                        "%.2f",
                        Math.toDegrees(
                                atual.heading()
                        )
                );


                telemetry.update();

                sleep(20);
            }


        } finally {

            if (follower != null) {
                follower.stop();
            }
        }
    }
}