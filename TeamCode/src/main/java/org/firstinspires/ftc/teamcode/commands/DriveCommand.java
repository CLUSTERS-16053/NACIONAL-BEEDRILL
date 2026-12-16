package org.firstinspires.ftc.teamcode.commands;

import java.util.function.DoubleSupplier;
import com.arcrobotics.ftclib.command.CommandBase;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.LocalizationSubsystem;

public final class DriveCommand extends CommandBase {
    private final DriveSubsystem drive;
    private final LocalizationSubsystem localization;
    private final DoubleSupplier x, y, rightX, rightY, voltage, dt;

    public DriveCommand(DriveSubsystem drive, LocalizationSubsystem localization,
            DoubleSupplier x, DoubleSupplier y, DoubleSupplier rightX, DoubleSupplier rightY,
            DoubleSupplier voltage, DoubleSupplier dt) {
        this.drive = drive;
        this.localization = localization;
        this.x = x;
        this.y = y;
        this.rightX = rightX;
        this.rightY = rightY;
        this.voltage = voltage;
        this.dt = dt;
        addRequirements(drive);
    }

    @Override
    public void execute() {
        drive.drive(x.getAsDouble(), y.getAsDouble(), rightX.getAsDouble(), rightY.getAsDouble(),
            localization, voltage.getAsDouble(), dt.getAsDouble());
    }

    @Override
    public void end(boolean interrupted) { drive.stop(); }
}
