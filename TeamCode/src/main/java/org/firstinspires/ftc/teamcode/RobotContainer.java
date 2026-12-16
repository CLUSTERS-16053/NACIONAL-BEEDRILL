package org.firstinspires.ftc.teamcode;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.CommandScheduler;
import com.arcrobotics.ftclib.gamepad.GamepadEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.ArrayList;
import java.util.List;
import java.util.function.DoubleSupplier;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.commands.DriveCommand;
import org.firstinspires.ftc.teamcode.commands.ShooterCommand;
import org.firstinspires.ftc.teamcode.commands.TurretCommand;
import org.firstinspires.ftc.teamcode.constants.ArenaConstants;
import org.firstinspires.ftc.teamcode.constants.DriveConstants;
import org.firstinspires.ftc.teamcode.constants.GamepadConstants;
import org.firstinspires.ftc.teamcode.localization.MecanumOdometry;
import org.firstinspires.ftc.teamcode.safety.SafetyManager;
import org.firstinspires.ftc.teamcode.sensors.RobotIMU;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.PollenSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.utils.TelemetryManager;

public final class RobotContainer {
    private final DriveSubsystem drive;
    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;
    private final TurretSubsystem turret;
    private final PollenSubsystem pollen;
    private final LocalizationSubsystem localization;
    private final VisionSubsystem vision;
    private final GamepadEx pilot, operator;
    private final SafetyManager safety;
    private final TelemetryManager telemetry;
    private final List<VoltageSensor> voltageSensors = new ArrayList<>();

    private final DriveCommand pilotDrive;
    private final ShooterCommand score;
    private final TurretCommand turretPositive, turretNegative;
    private final InstantCommand intakeToggle, intakeReverse, pollenToggle, spinToggle;
    private ArenaConstants.Alliance alliance = ArenaConstants.Alliance.RED;
    private long lastLoop, lastVoltage;
    private double dt, voltage = Double.NaN;

    public RobotContainer(HardwareMap map, Telemetry ds, Gamepad gamepad1, Gamepad gamepad2) {
        pilot = new GamepadEx(gamepad1);
        operator = new GamepadEx(gamepad2);
        telemetry = new TelemetryManager(ds);
        drive = new DriveSubsystem(map);
        intake = new IntakeSubsystem(map);
        shooter = new ShooterSubsystem(map);
        turret = new TurretSubsystem(map);
        pollen = new PollenSubsystem(map);
        localization = new LocalizationSubsystem(new MecanumOdometry(drive::encoder, yawSource(map)));
        vision = new VisionSubsystem(map, turret::angleAt);
        safety = new SafetyManager(drive, intake, shooter, turret, pollen, localization, vision);
        for (VoltageSensor sensor : map.voltageSensor) voltageSensors.add(sensor);

        pilotDrive = new DriveCommand(drive, localization, pilot::getLeftX, pilot::getLeftY,
            pilot::getRightX, () -> -pilot.getRightY(), () -> voltage, () -> dt);
        drive.setDefaultCommand(pilotDrive);

        score = new ShooterCommand(shooter, intake);
        turretPositive = new TurretCommand(turret, true);
        turretNegative = new TurretCommand(turret, false);
        intakeToggle = new InstantCommand(intake::toggleIntake, intake);
        intakeReverse = new InstantCommand(intake::toggleReverse, intake);
        pollenToggle = new InstantCommand(pollen::toggle, pollen);
        spinToggle = new InstantCommand(shooter::toggleSpin, shooter);
    }

    private static DoubleSupplier yawSource(HardwareMap map) {
        try {
            return new RobotIMU(map)::getYawRadians;
        } catch (RuntimeException e) {
            return () -> Double.NaN;
        }
    }

    public void initLoop(long now) {
        readButtons();
        if (pilot.wasJustPressed(GamepadConstants.ALLIANCE_RED)) alliance = ArenaConstants.Alliance.RED;
        if (pilot.wasJustPressed(GamepadConstants.ALLIANCE_BLUE)) alliance = ArenaConstants.Alliance.BLUE;
        if (operator.wasJustPressed(GamepadConstants.REFERENCE_CONFIRM)
                && operator.getButton(GamepadConstants.REFERENCE_MODIFIER)) turret.confirmReference();
        vision.poll(now);
        telemetry.init(now, alliance, turret, vision);
    }

    public void start(long now) {
        localization.start(ArenaConstants.startPose(alliance), now);
        lastLoop = now;
        readButtons();
    }

    public boolean beforeLoop(long now) {
        dt = (now - lastLoop) * 1e-9;
        lastLoop = now;
        readButtons();
        if (safety.stopped()) return false;
        safety.supervise(pilot.getButton(GamepadConstants.EMERGENCY_STOP), dt, score.isScheduled());
        if (safety.stopped()) {
            cancelCommands();
            return false;
        }

        turret.sample(now);
        vision.poll(now);
        localization.update(now, vision.measurement());
        if (now - lastVoltage > 250_000_000L) sampleVoltage(now);
        bindDrive();
        bindMechanisms();
        return true;
    }

    private void readButtons() {
        pilot.readButtons();
        operator.readButtons();
    }

    private void bindDrive() {
        if (pilot.wasJustPressed(GamepadConstants.DRIVE_FRAME)) drive.toggleFrame();
        if (pilot.wasJustPressed(GamepadConstants.DRIVE_PRECISION)) drive.togglePrecision();
        if (!localization.headingValid()) return;
        for (int i = 0; i < GamepadConstants.SNAP.length; i++) {
            if (pilot.wasJustPressed(GamepadConstants.SNAP[i])) {
                drive.setTargetRadians(Math.toRadians(DriveConstants.SNAP_HEADINGS_DEG[i]));
            }
        }
    }

    private void bindMechanisms() {
        if (operator.wasJustReleased(GamepadConstants.HOLD_TO_SCORE)) score.cancel();
        if (operator.wasJustPressed(GamepadConstants.SPIN_UP)) {
            if (score.isScheduled()) score.cancel();
            else spinToggle.schedule();
        } else if (operator.wasJustPressed(GamepadConstants.HOLD_TO_SCORE) && shooter.spinning()
                && intake.state() != IntakeSubsystem.State.FAULT) {
            score.schedule();
        }
        if (!score.isScheduled()) {
            if (operator.wasJustPressed(GamepadConstants.REVERSE)) intakeReverse.schedule();
            else if (operator.wasJustPressed(GamepadConstants.INTAKE)) intakeToggle.schedule();
        }

        if (operator.wasJustPressed(GamepadConstants.TURRET_CANCEL)) {
            turretPositive.cancel();
            turretNegative.cancel();
        } else if (!turret.moving()) {
            if (operator.wasJustPressed(GamepadConstants.TURRET_POSITIVE)) turretPositive.schedule();
            else if (operator.wasJustPressed(GamepadConstants.TURRET_NEGATIVE)) turretNegative.schedule();
        }
        if (operator.wasJustPressed(GamepadConstants.POLLEN)) pollenToggle.schedule();
    }

    private void sampleVoltage(long now) {
        lastVoltage = now;
        double lowest = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : voltageSensors) {
            try {
                double reading = sensor.getVoltage();
                if (reading > 0 && Double.isFinite(reading)) lowest = Math.min(lowest, reading);
            } catch (RuntimeException e) {
                // Outra fonte válida ainda pode fornecer a tensão.
            }
        }
        voltage = Double.isFinite(lowest) ? lowest : Double.NaN;
    }

    public void publish(long now) {
        telemetry.run(now, dt, voltage, drive, localization, vision, intake, turret, shooter, pollen, safety);
    }

    public void shutdown() {
        try {
            safety.stopAll("OpMode finalizado");
        } finally {
            try {
                cancelCommands();
            } finally {
                vision.close();
            }
        }
    }

    private void cancelCommands() {
        // O cancelAll de FTCLib 2.1.1 percorre o mesmo mapa que a chamada modifica.
        CommandScheduler.getInstance().cancel(pilotDrive, score, turretPositive, turretNegative,
            intakeToggle, intakeReverse, pollenToggle, spinToggle);
    }
}
