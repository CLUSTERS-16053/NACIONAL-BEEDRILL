package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;

public final class TurretCommand extends CommandBase {
    private final TurretSubsystem turret;
    private final boolean positive;

    public TurretCommand(TurretSubsystem turret, boolean positive) {
        this.turret = turret;
        this.positive = positive;
        addRequirements(turret);
    }

    @Override public void initialize() { turret.step(positive); }
    @Override public boolean isFinished() { return !turret.moving(); }
    @Override public void end(boolean interrupted) { turret.stop(); }
}
