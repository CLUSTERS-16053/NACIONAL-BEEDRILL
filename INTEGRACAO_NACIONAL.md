# BEEDRILL 16053 - integracao Regional / Nacional

Base Nacional: BEEDRILL16053-main.zip (possui TurretSubsystem e shooter de RPM fixo).
Origem Regional: BEEDRILL16053-main (1).zip.

## Driver Station
- Main TeleOp Nacional: gamepad 1 stick esquerdo = translacao field-centric; stick direito = escolha do heading (mantem a orientacao quando solto).
- Gamepad 2: A/B = passos da turret; Y = toggle do shooter. Comportamentos do Nacional preservados.
- Pedro - So Frente: exemplo autonomo original. Pedro 3 - Calibrar Encoder IMU: calibracao original.
- Intake: arquivo preservado, mas nao instanciado nem vinculado, como no Nacional.
- Selecao da alianca nao foi reintroduzida: o shooter atual nao usa essa informacao.

## Integracao
- Main e RobotContainer: adicionada a mecanum como comando padrao do FTCLib.
- DriveCommand: restaurado do Regional. DriveSubsystem, DriveConstants, MecanumOdometry, Pose2D, RobotIMU e configuracoes dos motores ja eram identicos.
- Pasta pedro integralmente restaurada do Regional. Dependencias Pedro revhub 3.0.0 e tuning 1.0.0 ja presentes em build.dependencies.gradle.
- Todos os subsistemas e constantes do Nacional mantidos sem alteracoes.

## Validacao pendente no robo
- Nao foi executada uma compilacao Android/Gradle: ambiente sem Android SDK e dependencias locais.
- Verificar HardwareMap, sentidos das rodas e orientacao da IMU com o robo apoiado de modo seguro, sob supervisao da equipe.
- TeleOp e Pedro usam convencoes/direcoes de motores diferentes e sao OpModes separados; nao instanciar os dois controladores simultaneamente.
- O Regional registra 420 ticks/volta e reducao 15:1. Se a transmissao fisica mudou, recalibrar antes de usar a odometria.
- Os ganhos HEADING_KP/KI/KD/KF do Pedro estao zerados no original; os demais coeficientes foram copiados sem retune. Validar heading antes de rodar autonomo.
- O exemplo Pedro original tem destino (-50, 30, 0) em cm/graus apesar do nome 'So Frente'; nao foi alterado.
