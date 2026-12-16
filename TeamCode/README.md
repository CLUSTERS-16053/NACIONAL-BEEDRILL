# Beedrill 16053 · TeleOp BIOBUZZ

Abra a pasta raiz do projeto no Android Studio, sincronize o Gradle e selecione o módulo `TeamCode`. Na Driver Station, use **Main TeleOp Nacional**. **InterpolationTest** é o OpMode de coleta de dados. A pasta `pedro/` conserva os fontes recebidos e está excluída do source set Android. O TeleOp inicializa a sua própria odometria mecanum. O documento `INTEGRACAO_NACIONAL.md` registra a integração anterior ao projeto atual.

## Controles provisórios

| Controle | Entrada | Ação |
| --- | --- | --- |
| G1 no INIT | B ou X | Seleciona aliança vermelha ou azul. Vermelha é a seleção inicial. |
| G1 | Stick esquerdo | Translada. O padrão é field-centric. |
| G1 | Stick direito | Aponta o chassi para o heading desejado. Ao soltar, mantém a referência. Com perda de heading, o eixo horizontal controla rotação manual. |
| G1 | X | Alterna entre field-centric e robot-centric. |
| G1 | LB | Alterna entre NORMAL e PRECISION. |
| G1 | D-pad ↑ → ↓ ← | Snap para 0°, −90°, 180° ou 90°. Mover o stick direito tem prioridade. |
| G1 | Back | Interrompe a movimentação e os mecanismos até reiniciar o OpMode. |
| G2 no INIT | Segurar Back e pressionar Start | Confirma a referência da turret depois de alinhá-la à marca física calibrada. |
| G2 | X | Alterna coleta e parada. Se estiver revertendo, o primeiro toque encerra a reversão. |
| G2 | LB | Alterna reversão e parada. A reversão tem limite de tempo. |
| G2 | A ou B | Solicita um passo positivo ou negativo da turret dentro da faixa útil. |
| G2 | D-pad ↓ | Cancela o movimento da turret. |
| G2 | D-pad ↑ | Alterna a garra. O primeiro toque comanda recolhimento. |
| G2 | Y | Alterna a flywheel a 2850 RPM. A primeira autorização comanda o fechamento do bloqueador antes de ligar o motor. |
| G2 | Segurar RB | Autoriza alimentação por até dois segundos com RPM estável. Soltar, atingir o prazo ou cancelar para intake e flywheel e comanda fechamento do bloqueador. |

O shooter aciona apenas o motor da flywheel e seu servo. O comando de pontuação ocupa shooter e intake juntos. Ele suspende a coleta, aguarda o bloqueador e usa o motor do segundo estágio para alimentar. O software depende do piloto para usar somente peças oficiais, respeitar o limite de quatro elementos sob controle conforme G407 e lançar apenas nas zonas e condições aplicáveis. Sem sensor de contagem, o número de peças fica a cargo da equipe. G403 exige ausência de movimento acionado na transição entre os períodos. O código aguarda comando do piloto para movimentar servos e motores. [Manual BIOBUZZ TU13](https://ftc-resources.firstinspires.org/ftc/game/cm-html/BIOBUZZ%20Competition%20Manual%20-%20TU13.htm)

## HardwareMap e calibração

| Mecanismo | Nomes | Configuração a conferir |
| --- | --- | --- |
| Mecanum | `frontLeft`, `frontRight`, `backLeft`, `backRight` | Sentidos originais, geometria, BRAKE, tração lateral e resposta ao joystick. Base de 75 mm, 15:1 e 28 ticks por volta do motor. |
| IMU | `imu` | Control Hub com logo para cima e USB para a esquerda, conforme o código base. Confirmar a instalação e yaw positivo anti-horário. |
| Intake | `intakeMotor`, `intakeMotor2` | Confirmar nome do segundo motor, direções e potências de coleta, reversão e alimentação. |
| Shooter | `shooterMotor`, `shooterBlocker` | Confirmar nome do servo e preencher as duas posições e o tempo mecânico do bloqueador. Verificar fechamento físico no repouso. O motor fica inibido sem calibração do bloqueador. |
| Turret | `Turret` | Por padrão o encoder independente liga na entrada de encoder dessa porta. Se estiver em outra porta existente, ajustar `ENCODER_PORT_NAME`. Confirmar sentido, engrenagens, folgas, margem, referência e parada. |
| Garra de pólen | `pollenLeft`, `pollenRight` | Confirmar nomes e calibrar as quatro posições separadamente. A saída permanece inibida enquanto faltarem dados. |
| Webcam | `Webcam 1` | Confirmar nome, resolução, intrínsecos e montagem CHASSIS ou TURRET. |

A turret tem faixa nominal de 0 a 359° e uma margem inicial provisória de 10° em cada lado. Com o mentor, estabeleça uma marca segura no interior da faixa, meça o ângulo e preencha `REFERENCE_MARK_DEG`. Posicione o mecanismo manualmente na marca pelo procedimento da equipe antes de confirmar no INIT. O software associa os ticks lidos ao ângulo da marca. O sentido positivo do motor deve elevar o ângulo lido. A proporção nominal de `28 × (68 / 13)` fornece aproximadamente **2,46° por tick**. Folga e ruído podem piorar a precisão. Os limites são monitorados em coordenadas mecânicas e o alvo sofre limitação antes de energizar o motor. Uma falha de referência, direção, salto, margem, travamento ou prazo interrompe a turret. Sem sensor absoluto, o software depende da confirmação física e não detecta todos os casos de escorregamento entre o eixo e o encoder.

Faça a validação em bancada com proteções e mentor, primeiro com as rodas suspensas, depois em baixa velocidade. Confira cada entrada/sentido, sinal do yaw, translação direita, parada de emergência, movimento e cancelamento da turret, blocagem do shooter, reversão, sequência de alimentação e garra. Ganhos da mecanum, tolerâncias, compensação lateral, limites temporais, potências e poses iniciais são parâmetros de bancada. Os quatro ganhos já usados no shooter foram preservados em **20,3 / 0 / 0 / 17,5**.

## Convenções e localização

A pose usa X e Y em centímetros a partir dos canto do campo adotado pela equipe. O eixo +X vai do lado vermelho para o azul, e o +Y completa o referencial com +Z para cima. Heading 0° aponta para +X e cresce no sentido anti-horário. Internamente o EKF opera em radianos. Nas coordenadas do chassi, os comandos são direita, frente e rotação anti-horária. A odometria aplica um fator lateral próprio. **A pose vermelha do ZIP é provisória.** A pose azul foi calculada por espelhamento de X e de heading no centro do campo. Confirme as duas poses e a orientação da estação no robô real.

O manual confirma o lado de 365,75 cm e a profundidade nominal de célula em torno de 30,5 cm. Os centros de colmeia, deslocamentos e inclinação de `ArenaConstants` foram mantidos como estimativas da equipe. Confirme-os no CAD e no campo do evento. Os centros das células representam cenários geométricos e variam quando a colmeia muda de estado. [Manual BIOBUZZ TU13, seções 9 e 10](https://ftc-resources.firstinspires.org/ftc/game/cm-html/BIOBUZZ%20Competition%20Manual%20-%20TU13.htm)

A câmera detecta as tags 30 a 45 de 3,25 pol. como tags individuais, com o SDK 11.2.1. Distância e pose relativa aparecem quando o quadro é recente e passa pelos filtros. A câmera e a odometria podem operar independentemente. O EKF usa os incrementos de encoders e IMU, prevê covariância e realiza correção absoluta apenas com âncoras imóveis, medidas e cadastradas em `FIXED_TAGS`, câmera calibrada e pose compatível. A lista de âncoras começa vazia. Tags móveis das células são excluídas da correção mesmo se seu ID for listado como âncora. Em TURRET, o ajuste global utiliza o ângulo interpolado do encoder na captura e uma transformação pivô–chassi calibrada. Na falta de histórico, a correção é rejeitada. [Manual BIOBUZZ TU13, §9.9](https://ftc-resources.firstinspires.org/ftc/game/cm-html/BIOBUZZ%20Competition%20Manual%20-%20TU13.htm) · [FIRST FTC Docs, AprilTag Localization](https://ftc-docs.firstinspires.org/en/latest/apriltag/vision_portal/apriltag_localization/apriltag-localization.html)

O estimador usa distância de Mahalanobis, atualização de Joseph e histórico circular para corrigir no ciclo mais próximo da captura e repetir o movimento posterior. Valide covariâncias, filtros de detecção, sincronismo, offsets e conversões em um ensaio com uma referência de posição conhecida. Leitura velha, repetida, inválida ou incompatível é descartada. Uma interrupção da IMU libera pilotagem robot-centric manual e sinaliza perda de localização. A odometria após recuperação indica qualidade degradada até uma referência de pose confiável. Os controles avançados de velocidade, feedforward, bateria e monitor de deslizamento estão desligados por padrão. O monitor compara yaw de rodas e IMU e indica suspeita, sem alterar o acionamento. O cache do REV Hub segue o modo padrão do SDK.

## InterpolationTest

Em área de teste apropriada, use D-pad ↑ ↓ no G1 para editar o RPM informado e pressione A com um quadro válido para registrar distância, valor informado, RPM lido, ID, margem e timestamp. O OpMode lê o encoder se estiver disponível. O valor informado é apenas um registro. Ao sair, ele grava os pares em um CSV `beedrill-interpolation-*.csv` na pasta de dados do Robot Controller (`AppUtil.ROBOT_DATA_DIR`). As linhas também ficam no Robot Log com a etiqueta `BeedrillInterpolation`.

Insira os pontos conferidos em `InterpolationConstants.EXPERIMENTAL_POINTS`, com distâncias crescentes e distintas. A tabela inicia vazia e fica disponível para consulta no OpMode de calibração. `LinearInterpolation` valida pelo menos dois pontos finitos e retorna um resultado vazio fora do intervalo calibrado. Nenhuma tabela experimental altera o RPM usado no TeleOp.

## Estrutura

- **Main, RobotContainer** inicializam o HardwareMap, selecionam a aliança, ligam os gamepads e executam o scheduler uma vez por ciclo.
- **subsystems/** contém DriveSubsystem, LocalizationSubsystem, VisionSubsystem, IntakeSubsystem, ShooterSubsystem, TurretSubsystem e PollenSubsystem.
- **commands/** contém DriveCommand, ShooterCommand e TurretCommand. A coleta, reversão, flywheel e garra usam InstantCommand com requisitos declarados e estados mantidos nos subsistemas.
- **controllers/** contém MecanumController, HeadingController e SlewRateLimiter.
- **localization/** contém Pose2D, MecanumOdometry, PoseEstimator, KalmanFilter e VisionMeasurement.
- **constants/** contém Arena, Drive, Gamepad, Intake, Interpolation, Localization, Pollen, Shooter, Turret e Vision.
- **config/, sensors/, safety/, utils/** contêm DcMotorConfig, PIDConfig, RobotIMU, SafetyManager, LinearInterpolation, MathUtils e TelemetryManager.
- **tests/** contém somente o OpMode InterpolationTest. **pedro/** contém a versão original arquivada no código-fonte.

## Compatibilidade e validação

A auditoria encontrou duas rotas de localização no ZIP. O `Main` usava `MecanumOdometry`, enquanto a configuração e os tuners do Pedro instanciavam `DriveEncoderImuLocalizer` com convenções próprias. A malha ativa deriva da `MecanumOdometry` original e compartilha a ordem e os sinais das rodas com a cinemática do TeleOp. O intake original tinha um motor e ficava fora do `RobotContainer`. O shooter mantinha RPM fixo sem supervisionar o bloqueador. A turret zerava o encoder no INIT e envolvia a referência em 360°, um risco para o cabo. A implementação atual associa o encoder à marca física, restringe o alvo no espaço mecânico e registra as falhas na telemetria.

A base usa Gradle 9.1.0, Android Gradle Plugin 8.13.2, Android SDK 34, código Java 8 executado pelo toolchain JDK 17 e FTC SDK 11.2.1. FTCLib 2.1.1, Pedro revhub 3.0.0 e Pedro tuning 1.0.0 continuam declarados. A declaração de FTCLib repetida no Gradle original resolve para uma única versão. Compilar via `gradlew.bat :TeamCode:assembleDebug` (Windows) ou `./gradlew :TeamCode:assembleDebug` (Linux/macOS). SDK 12 introduz uma API diferente para clusters de AprilTags. Uma atualização de SDK exige migração dos tipos da visão. Valide a combinação do app com a Driver Station usada no evento. [FTC SDK oficial](https://github.com/FIRST-Tech-Challenge/FtcRobotController/blob/master/README.md) · [FTCLib 2.1.1](https://github.com/FTCLib/FTCLib/releases/tag/v2.1.1)

A compilação Android offline de `:TeamCode:assembleDebug` terminou com **BUILD SUCCESSFUL** e gerou o APK de depuração. O APK contém os dois OpModes da equipe e nenhum fonte do pacote legado `teamcode.pedro`. Também passaram 37 verificações em Java de cinemática, slew, heading, recuperação de yaw, odometria, EKF e interpolação. As dependências do ZIP original foram preservadas. A compilação registrou avisos de depreciação do Gradle/SDK e empacotamento das bibliotecas nativas sem remover símbolos.

A validação de motores, servos, encoder, câmera, pose de campo e regras operacionais no robô continua pendente. A entrega não foi instalada em um Control Hub.

