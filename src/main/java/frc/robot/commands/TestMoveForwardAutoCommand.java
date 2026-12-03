package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.TankDriveSubsystem;

public class TestMoveForwardAutoCommand extends Command {
    TankDriveSubsystem tankDriveSubsystem;
    Timer timer = new Timer();

    public TestMoveForwardAutoCommand(TankDriveSubsystem tankDriveSubsystem) {
        this.tankDriveSubsystem = tankDriveSubsystem;
    }

    @Override
    public void initialize() {
        timer.restart();
    }

    @Override
    public void execute() {
        double drivePower = 0.2;
        tankDriveSubsystem.drive(drivePower, 0);
    }

    @Override
    public void end(boolean isInterrupted) {
        tankDriveSubsystem.drive(0, 0);
        timer.stop();
    }

    @Override
    public boolean isFinished() {
        if (timer.hasElapsed(5)) {
            return true;
        }
        return false;
    }

}
