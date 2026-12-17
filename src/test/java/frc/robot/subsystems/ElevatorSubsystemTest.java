package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertNotNull;
import static org.junit.jupiter.api.Assertions.assertTrue;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.SimHooks;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.commands.ElevatorCommand;
import java.util.concurrent.atomic.AtomicReference;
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

  /**
   * Demonstrates using a loop + simulated time ({@link SimHooks#stepTiming}) to test how
   * repeated {@code execute()} calls compound state ({@code targetHeight} and
   * {@code SlewRateLimiter}) over time.
   */
  @Test
  void executeCompoundsTargetHeightAndRampsOutputOverTime() {
    // Pause sim timing so we control each 20ms robot loop tick deterministically.
    SimHooks.pauseTiming();
    try {
      // Negative joystick Y pushes the elevator up (targetHeight -= joystick).
      AtomicReference<Double> joystickY = new AtomicReference<>(-0.5);
      ElevatorCommand command = new ElevatorCommand(elevatorSubsystem, joystickY::get);

      CommandScheduler.getInstance().schedule(command);

      double previousMagnitude = 0.0;
      boolean observedRampUp = false;

      // Simulate 15 periodic loops (15 * 20ms = 0.30 seconds).
      for (int tick = 0; tick < 15; tick++) {
        SimHooks.stepTiming(0.02);
        CommandScheduler.getInstance().run();

        // ElevatorCommand spins with -power, so magnitude is Math.abs(getLastPower()).
        double currentMagnitude = Math.abs(elevatorSubsystem.getLastPower());

        // Verify output never exceeds the configured max incline speed.
        assertTrue(
            currentMagnitude <= ElevatorConstants.kMaxInclineSpeed + 1e-4,
            "Motor output exceeded kMaxInclineSpeed at tick " + tick
                + " (power=" + currentMagnitude + ")");

        if (currentMagnitude > previousMagnitude) {
          observedRampUp = true;
        }
        previousMagnitude = currentMagnitude;
      }

      // Over multiple execute() calls, targetHeight compounded and SlewRateLimiter ramped output up.
      assertTrue(observedRampUp, "Expected motor output to ramp up across execute() ticks");
      assertTrue(previousMagnitude > 0.0, "Expected non-zero elevator output after looping");

      // Canceling the command triggers end() and stops the motor.
      CommandScheduler.getInstance().cancel(command);
    } finally {
      SimHooks.resumeTiming();
    }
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
