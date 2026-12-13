package frc.robot.subsystems;

import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.TalonFX;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.ElevatorConstants;

public class ElevatorSubsystem extends SubsystemBase implements AutoCloseable {
    TalonFX elevatorMotor = new TalonFX(ElevatorConstants.kMotorID);
    private double lastPower = 0.0;

    public ElevatorSubsystem() {
        TalonFXConfiguration config = new TalonFXConfiguration();
        CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
        limits.StatorCurrentLimit = 39;
        elevatorMotor.getConfigurator().apply(config);
    }

    public void spin(double power) {
        lastPower = power;
        elevatorMotor.set(power);
    }

    public double getLastPower() {
        return lastPower;
    }

    public double getInchesTraveled() {
        return elevatorMotor.getPosition().getValueAsDouble() * ElevatorConstants.kWinchDiameter * Math.PI / ElevatorConstants.kGearReduction * 2;
    }

    @Override
    public void close() {
        elevatorMotor.close();
    }
}
