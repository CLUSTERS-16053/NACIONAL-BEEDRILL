package org.firstinspires.ftc.teamcode.utils;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.constants.ArenaConstants;
import org.firstinspires.ftc.teamcode.constants.IntakeConstants;
import org.firstinspires.ftc.teamcode.localization.Pose2D;
import org.firstinspires.ftc.teamcode.safety.SafetyManager;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PollenSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;

public final class TelemetryManager {
    private static final long PERIOD_NS = 200_000_000;
    private final Telemetry telemetry;
    private long lastUpdate, loops;
    private double totalLoop, maxLoop;

    public TelemetryManager(Telemetry telemetry) { this.telemetry = telemetry; }

    public void init(long now, ArenaConstants.Alliance alliance, TurretSubsystem turret, VisionSubsystem vision) {
        if (!due(now)) return;
        telemetry.addData("Aliança (G1 B/X)", alliance);
        telemetry.addData("Turret (G2 Back + Start, na marca)", turret.state());
        telemetry.addData("Câmera", vision.status());
        telemetry.update();
    }

    public void run(long now, double dt, double voltage, DriveSubsystem drive, LocalizationSubsystem loc,
            VisionSubsystem vision, IntakeSubsystem intake, TurretSubsystem turret, ShooterSubsystem shooter,
            PollenSubsystem pollen, SafetyManager safety) {
        loops++;
        totalLoop += dt;
        maxLoop = Math.max(maxLoop, dt);
        if (!due(now)) return;
        telemetry.addLine("DRIVETRAIN");
        telemetry.addData("Modo", drive.mode());
        telemetry.addData("Heading atual / alvo / erro (°)", "%.1f / %.1f / %.1f",
            Math.toDegrees(loc.headingRadians()), drive.targetDegrees(), drive.errorDegrees());
        telemetry.addData("Potência FL FR BL BR", "%.2f  %.2f  %.2f  %.2f",
            drive.power(0), drive.power(1), drive.power(2), drive.power(3));
        telemetry.addData("Velocidade X / Y (cm/s), yaw (°/s)", "%.1f / %.1f / %.1f",
            loc.vx(), loc.vy(), Math.toDegrees(loc.omega()));
        if (drive.slipSuspected()) telemetry.addLine("Possível deslizamento nas rodas");
        error(drive.fault());

        telemetry.addLine("LOCALIZAÇÃO");
        pose("Odometria", loc.rawPose());
        pose("EKF", loc.pose());
        telemetry.addData("EKF / Pose timestamp ns", "%s / %d", loc.quality(), loc.timestamp());
        telemetry.addData("σ X/Y (cm), heading (°)", "%.1f / %.1f / %.1f", loc.std(0),
            loc.std(1), Math.toDegrees(loc.std(2)));
        telemetry.addData("Última correção (s) / Rejeitadas EKF", "%.2f / %d",
            age(now, loc.lastCorrection()), loc.rejected());
        error(loc.fault());

        telemetry.addLine("VISÃO");
        telemetry.addData("Câmera / Tags no quadro", "%s / %s", vision.status(), vision.tags());
        AprilTagDetection tag = vision.observation(now);
        if (tag != null) {
            telemetry.addData("Tag / cm / qualidade", "%d / %.1f / %.1f",
                tag.id, tag.ftcPose.range, tag.decisionMargin);
        }
        telemetry.addData("Última detecção (s) / Rejeitadas para pose global", "%.2f / %d",
            age(now, vision.lastDetection()), vision.rejectedGlobal());
        telemetry.addData("Pose visual", vision.globalStatus());
        error(vision.fault());

        telemetry.addLine("MECANISMOS");
        telemetry.addData("Intake / P1 / P2", "%s / %.2f / %.2f",
            intake.state(), intake.firstPower(), intake.secondPower());
        telemetry.addData("Limite G407 (contagem manual)", IntakeConstants.BIOBUZZ_CONTROL_LIMIT);
        error(intake.fault());
        telemetry.addData("Turret / ticks / físico / alvo (°)", "%s / %d / %.1f / %.1f",
            turret.state(), turret.ticks(), turret.physicalAngle(), turret.target());
        telemetry.addData("Turret faixa de comando (°)", "%.0f a %.0f",
            TurretSubsystem.safeMin(), TurretSubsystem.safeMax());
        error(turret.fault());
        telemetry.addData("Shooter / RPM / alvo / bloqueador", "%s / %.0f / %.0f / %s",
            shooter.state(), shooter.measuredRPM(), shooter.targetRPM(), shooter.gateStatus());
        telemetry.addData("Encoder do shooter válido", shooter.sensorValid());
        error(shooter.fault());
        telemetry.addData("Pólen / esquerda / direita", "%s / %.3f / %.3f",
            pollen.status(), pollen.leftTarget(), pollen.rightTarget());
        error(pollen.fault());

        telemetry.addLine("SISTEMA");
        telemetry.addData("Bateria (V) / Loop médio (Hz)", "%.2f / %.1f", voltage, loops / totalLoop);
        telemetry.addData("Loop médio / máximo (ms)", "%.1f / %.1f", totalLoop / loops * 1000, maxLoop * 1000);
        telemetry.addData("Segurança", safety.status());
        telemetry.update();
    }

    private boolean due(long now) {
        if (now - lastUpdate < PERIOD_NS) return false;
        lastUpdate = now;
        return true;
    }

    private void pose(String label, Pose2D pose) {
        telemetry.addData(label, "%.1f cm, %.1f cm, %.1f°", pose.getX(), pose.getY(),
            pose.getHeadingDegrees());
    }

    private void error(String fault) {
        if (!fault.isEmpty()) telemetry.addLine(fault);
    }

    private double age(long now, long time) { return time > 0 ? (now - time) * 1e-9 : Double.NaN; }
}
