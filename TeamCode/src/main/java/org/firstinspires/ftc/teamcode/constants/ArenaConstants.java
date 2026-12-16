package org.firstinspires.ftc.teamcode.constants;

//Bibliotecas e dependências necessárias para a definição das constantes
import org.firstinspires.ftc.teamcode.localization.Pose2D;

// Constantes relacionadas às dimensões e posições utilizadas
// para representar a arena no sistema de coordenadas do robô.
public final class ArenaConstants {

    private ArenaConstants() {}

    // Dimensões gerais da arena em centímetros
    public static final double FIELD_SIZE_CM = 365.75;

    // Coordenada correspondente ao centro da arena
    public static final double FIELD_CENTER_CM = FIELD_SIZE_CM / 2.0;

    // Medida de referência do projeto original. Confirmar no desenho e na arena do evento.
    public static final double HIVE_CENTER_TO_CENTER_CM = 64.75;

    // Coordenada X do centro da colmeia vermelha
    public static final double RED_HIVE_X =
            FIELD_CENTER_CM - HIVE_CENTER_TO_CENTER_CM / 2.0;

    // Coordenada X do centro da colmeia azul
    public static final double BLUE_HIVE_X =
            FIELD_CENTER_CM + HIVE_CENTER_TO_CENTER_CM / 2.0;

    // Valores provisórios, sem uso como âncoras fixas.
    // Medidas utilizadas no cálculo geométrico da posição
    // das células em relação ao centro da colmeia
    public static final double CELL_GAP_CM = 47.85;
    public static final double CELL_DEPTH_CM = 30.58;

    // Ângulo utilizado para projetar a posição das células no sistema de coordenadas da arena
    public static final double HIVE_TILT_DEGREES = 30.0;

    // Distância entre o ponto de referência da colmeia e o centro de uma célula
    public static final double CELL_CENTER_FROM_PIVOT_CM = CELL_GAP_CM / 2.0 + CELL_DEPTH_CM / 2.0;


    // Projeta essa distância sobre o eixo Y da arena
    public static final double CELL_FIELD_OFFSET_CM =
        CELL_CENTER_FROM_PIVOT_CM * Math.cos(Math.toRadians(HIVE_TILT_DEGREES));

    // Calculo para centro da célula esquerda e direita
    public static final double LEFT_CELL_Y = FIELD_CENTER_CM - CELL_FIELD_OFFSET_CM;
    public static final double RIGHT_CELL_Y = FIELD_CENTER_CM + CELL_FIELD_OFFSET_CM;

    // Poses das células da aliança vermelha
    public static final Pose2D RED_LEFT_CELL =
            new Pose2D(RED_HIVE_X, LEFT_CELL_Y, 0.0);

    public static final Pose2D RED_RIGHT_CELL =
            new Pose2D(RED_HIVE_X, RIGHT_CELL_Y, 0.0);

    // Poses das células da aliança azul
    public static final Pose2D BLUE_LEFT_CELL =
            new Pose2D(BLUE_HIVE_X, LEFT_CELL_Y, 0.0);

    public static final Pose2D BLUE_RIGHT_CELL =
            new Pose2D(BLUE_HIVE_X, RIGHT_CELL_Y, 0.0);

    // Pose inicial provisória da equipe. Confirmar a colocação em cada aliança.
    public static final Pose2D TELEOP_START_POSE =
            new Pose2D(85, 185, 180.0);

    public static Pose2D startPose(Alliance alliance) {
        double x = TELEOP_START_POSE.getX();
        double y = TELEOP_START_POSE.getY();
        double heading = TELEOP_START_POSE.getHeadingDegrees();
        return alliance == Alliance.BLUE
            ? new Pose2D(FIELD_SIZE_CM - x, y, 180 - heading)
            : new Pose2D(x, y, heading);
    }

    // Alianças disponíveis para configuração do robô
    public enum Alliance {
        RED,
        BLUE
    }
}