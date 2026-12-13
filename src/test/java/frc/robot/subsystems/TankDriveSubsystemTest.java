package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertNotNull;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Unit tests for {@link TankDriveSubsystem} and {@link frc.robot.commands.TankDriveCommand}.
 */
class TankDriveSubsystemTest {
  private TankDriveSubsystem tankDriveSubsystem;

  @BeforeEach
  void setUp() {
    // Initialize the WPILib Hardware Abstraction Layer (HAL) in simulation mode.
    // Without this, WPILib and vendor devices (SparkMax, Pigeon2, DriverStation)
    // cannot be created in a unit test because there is no physical roboRIO running.
    // The 500ms timeout gives HAL up to 0.5 seconds to start up.
    HAL.initialize(500, 0);

    // Enable the simulated DriverStation so CommandScheduler.run() will execute commands
    // and motor controllers won't stay disabled (which would force all outputs to 0).
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    // Clear any leftover commands from previous tests before creating the subsystem.
    CommandScheduler.getInstance().cancelAll();
    tankDriveSubsystem = new TankDriveSubsystem();
  }

  @AfterEach
  void tearDown() {
    // Stop any running commands and disable the simulated DriverStation after each test.
    CommandScheduler.getInstance().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();

    // Close the subsystem to release its CAN motor controllers and gyro so the next test
    // can construct a fresh TankDriveSubsystem with the same CAN IDs.
    if (tankDriveSubsystem != null) {
      tankDriveSubsystem.close();
      tankDriveSubsystem = null;
    }
  }

  @Test
  void subsystemInitializes() {
    assertNotNull(tankDriveSubsystem);
  }

  // =========================================================================
  // Additional tests students should consider:
  // - Test drive(drivePower, turnPower) outputs: verify left motor receives (drivePower - turnPower)
  //   and right motor receives (drivePower + turnPower) for forward, backward, and point turns.
  // - Test setPosition(Pose2d) and getPosition(): resetting pose should update
  //   DifferentialDrivePoseEstimator to the expected X, Y, and heading.
  // - Test periodic() odometry update: simulate left/right encoder travel and Pigeon2 yaw,
  //   call periodic(), and verify getPosition() advances accurately.
  // - Test getSpeedMeters(): verify conversion from motor RPM to meters per second.
  // - Test TankDriveCommand joystick deadband: inputs smaller than kJoystickDeadband
  //   should produce zero turn/drive command.
  // - Test AccelLimiter and MotorPowerController behavior during rapid acceleration/braking.
  // - Test TankDriveCommand.end() stops both drive motors (drive(0, 0)).
  // =========================================================================
}
