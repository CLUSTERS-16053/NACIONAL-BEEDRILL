package org.firstinspires.ftc.teamcode.commands;

import com.arcrobotics.ftclib.command.CommandBase;
import org.firstinspires.ftc.teamcode.constants.ShooterConstants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

public final class ShooterCommand extends CommandBase {
    private final ShooterSubsystem shooter;
    private final IntakeSubsystem intake;
    private long authorizedAt;

    public ShooterCommand(ShooterSubsystem shooter, IntakeSubsystem intake) {
        this.shooter = shooter;
        this.intake = intake;
        addRequirements(shooter, intake);
    }

    @Override
    public void initialize() {
        authorizedAt = System.nanoTime();
        intake.stop();
    }

    @Override
    public void execute() {
        boolean allowed = intake.state() != IntakeSubsystem.State.FAULT && !isFinished();
        if (shooter.authorizeFeed(allowed)) {
            intake.feed();
            if (intake.state() == IntakeSubsystem.State.FAULT) shooter.authorizeFeed(false);
        } else if (intake.state() == IntakeSubsystem.State.FEEDING) {
            intake.stop();
        }
    }

    @Override
    public boolean isFinished() {
        return !shooter.spinning() || intake.state() == IntakeSubsystem.State.FAULT
            || (System.nanoTime() - authorizedAt) * 1e-9 >= ShooterConstants.SCORE_HOLD_LIMIT_SECONDS;
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
        shooter.stop();
    }
}
