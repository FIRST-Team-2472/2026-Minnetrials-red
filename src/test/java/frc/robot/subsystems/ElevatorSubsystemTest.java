package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertNotNull;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Unit tests for {@link ElevatorSubsystem} and {@link frc.robot.commands.ElevatorCommand}.
 */
class ElevatorSubsystemTest {
  private ElevatorSubsystem elevatorSubsystem;

  @BeforeEach
  void setUp() {
    // Initialize the WPILib Hardware Abstraction Layer (HAL) in simulation mode.
    // Without this, WPILib and vendor devices (TalonFX, SparkMax, DriverStation)
    // cannot be created in a unit test because there is no physical roboRIO running.
    // The 500ms timeout gives HAL up to 0.5 seconds to start up.
    HAL.initialize(500, 0);

    // Enable the simulated DriverStation so CommandScheduler.run() will execute commands
    // and motor controllers won't stay disabled (which would force all outputs to 0).
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    // Clear any leftover commands from previous tests before creating the subsystem.
    CommandScheduler.getInstance().cancelAll();
    elevatorSubsystem = new ElevatorSubsystem();
  }

  @AfterEach
  void tearDown() {
    // Stop any running commands and disable the simulated DriverStation after each test.
    CommandScheduler.getInstance().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();

    // Close the subsystem to release its CAN motor controller before the next test.
    if (elevatorSubsystem != null) {
      elevatorSubsystem.close();
      elevatorSubsystem = null;
    }
  }

  @Test
  void subsystemInitializes() {
    assertNotNull(elevatorSubsystem);
  }

  // =========================================================================
  // Additional tests students should consider:
  // - Test getInchesTraveled() conversion math: given a simulated TalonFX rotor position
  //   (via elevatorSubsystem.elevatorMotor.getSimState().setRawRotorPosition(...)), verify
  //   getInchesTraveled() matches rotations * kWinchDiameter * PI / kGearReduction * 2.
  // - Test spin(power) sets the TalonFX motor output/voltage in simulation.
  // - Test ElevatorCommand deadband: joystick values within ControllerConstants.kXboxDeadband
  //   should not change targetHeight.
  // - Test ElevatorCommand height clamping: targetHeight must stay within [0, kMaxHeight]
  //   even with sustained max joystick input.
  // - Test ElevatorCommand output clamping: motor power must stay within
  //   [kMaxDeclineSpeed, kMaxInclineSpeed] and respect the SlewRateLimiter.
  // - Test ElevatorCommand.end() sets elevator motor power to 0 when interrupted/canceled.
  // =========================================================================
}
