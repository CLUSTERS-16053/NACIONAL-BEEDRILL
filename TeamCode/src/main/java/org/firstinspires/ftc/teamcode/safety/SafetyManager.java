package org.firstinspires.ftc.teamcode.safety;

import org.firstinspires.ftc.teamcode.constants.DriveConstants;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PollenSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

public final class SafetyManager {
    private final DriveSubsystem drive;
    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;
    private final TurretSubsystem turret;
    private final PollenSubsystem pollen;
    private final LocalizationSubsystem localization;
    private final VisionSubsystem vision;
    private String stopReason = "";

    public SafetyManager(DriveSubsystem drive, IntakeSubsystem intake, ShooterSubsystem shooter,
            TurretSubsystem turret, PollenSubsystem pollen, LocalizationSubsystem localization, VisionSubsystem vision) {
        this.drive = drive;
        this.intake = intake;
        this.shooter = shooter;
        this.turret = turret;
        this.pollen = pollen;
        this.localization = localization;
        this.vision = vision;
    }

    public void supervise(boolean pilotStop, double loopSeconds, boolean scoreScheduled) {
        if (stopped()) return;
        if (pilotStop) {
            stopAll("Parada do piloto");
        } else if (loopSeconds > DriveConstants.MAX_LOOP_GAP_SECONDS) {
            stopAll("Intervalo excessivo do loop");
        } else if (intake.state() == IntakeSubsystem.State.FEEDING && !scoreScheduled) {
            intake.stop();
            shooter.stop();
        }
    }

    public void stopAll(String reason) {
        if (stopReason.isEmpty()) stopReason = reason;
        drive.emergencyStop();
        intake.stop();
        shooter.stop();
        turret.stop();
        pollen.stop();
    }

    public boolean stopped() { return !stopReason.isEmpty(); }

    public String status() {
        if (stopped()) return stopReason;
        if (!drive.fault().isEmpty() || !intake.fault().isEmpty() || !shooter.fault().isEmpty()
                || !turret.fault().isEmpty() || !pollen.fault().isEmpty()) return "Verificar mecanismos";
        if (!localization.headingValid()) return "Pilotagem relativa ao robô";
        if (!vision.fault().isEmpty() || "ERROR".equals(vision.status())) return "Operando sem câmera";
        return "Operacional";
    }
}
