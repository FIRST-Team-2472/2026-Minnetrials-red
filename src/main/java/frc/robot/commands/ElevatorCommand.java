package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.subsystems.ElevatorSubsystem;

public class ElevatorCommand extends Command {
    ElevatorSubsystem elevatorSubsystem;
    SlewRateLimiter speedLimiter;
    Supplier<Double> joystick;
    double targetHeight;
    PIDController pid;

    public ElevatorCommand(ElevatorSubsystem elevatorSubsystem, Supplier<Double> joystick) {
        this.elevatorSubsystem = elevatorSubsystem;
        this.joystick = joystick;
        pid = new PIDController(0.01, 0, 0);
        speedLimiter = new SlewRateLimiter(ElevatorConstants.kMaxAccel);
        addRequirements(elevatorSubsystem);
    }

    @Override
    public void initialize() {
        targetHeight = 0;
    }

    @Override
    public void execute() {
        //targetHeight = elevatorSubsystem.getInchesTraveled();
        double power;

        if (Math.abs(joystick.get()) >= ControllerConstants.kXboxDeadband) {
            targetHeight -= joystick.get(); // Adjust the scaling factor as needed
        }

        targetHeight = Math.min(targetHeight, ElevatorConstants.kMaxHeight); //0 is max height
        targetHeight = Math.max(targetHeight, 0); //0 is min height

        SmartDashboard.putNumber("Target Height", targetHeight);

        power = speedLimiter.calculate(pid.calculate(targetHeight, elevatorSubsystem.getInchesTraveled()));
        power = MathUtil.clamp(power, -ElevatorConstants.kMaxSpeed, ElevatorConstants.kMaxSpeed);
        SmartDashboard.putNumber("Elevator Power", -power);
        SmartDashboard.putNumber("Measured Height", elevatorSubsystem.getInchesTraveled());
        elevatorSubsystem.spin(-power);
    }

    @Override
    public void end(boolean isInterrupted) {
        elevatorSubsystem.spin(0);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}