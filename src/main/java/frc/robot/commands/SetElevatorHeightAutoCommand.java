package frc.robot.commands;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.MotorPowerController;
import frc.robot.subsystems.ElevatorSubsystem;

public class SetElevatorHeightAutoCommand extends Command {
    private final ElevatorSubsystem elevatorSubsystem;
    private final int targetHeight;
    private double error = 100; // 

    MotorPowerController motorPowerController;
    Timer timer = new Timer();

    public SetElevatorHeightAutoCommand(ElevatorSubsystem elevatorSubsystem, int targetHeight) {
        this.elevatorSubsystem = elevatorSubsystem;
        this.targetHeight = targetHeight;
        motorPowerController = new MotorPowerController(0, 0, 0, 0, 0, 0, 0);
    }

    @Override
    public void initialize() {
        timer.restart();
    }

    // Called every time the scheduler runs while the command is scheduled.
    @Override
    public void execute() {
        elevatorSubsystem.spin(motorPowerController.calculate(targetHeight, elevatorSubsystem.getInchesTraveled()));
        error = Math.abs(targetHeight - elevatorSubsystem.getInchesTraveled());
    }
   
    // Called once the command ends or is interrupted.
    @Override
    public void end(boolean interrupted) {}

    // Returns true when the command should end.
    @Override
    public boolean isFinished() {
        return timer.hasElapsed(5) || error < 1;
    }
}