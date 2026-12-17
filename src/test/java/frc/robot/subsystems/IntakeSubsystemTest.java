package frc.robot.subsystems;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotNull;

import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc.robot.Constants.IntakeConstants;
import frc.robot.commands.IntakeCommand;
import java.util.concurrent.atomic.AtomicBoolean;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/**
 * Unit tests for {@link IntakeSubsystem} and {@link IntakeCommand}.
 */
class IntakeSubsystemTest {
  private IntakeSubsystem intakeSubsystem;

  @BeforeEach
  void setUp() {
    // Initialize the WPILib Hardware Abstraction Layer (HAL) in simulation mode.
    // Without this, WPILib and vendor devices (SparkMax, TalonFX, Pigeon2, DriverStation)
    // cannot be created in a unit test because there is no physical roboRIO running.
    // The 500ms timeout gives HAL up to 0.5 seconds to start up.
    HAL.initialize(500, 0);

    // Enable the simulated DriverStation so CommandScheduler.run() will execute commands
    // and motor controllers won't stay disabled (which would force all outputs to 0).
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();

    // Clear any leftover commands from previous tests before creating the subsystem.
    CommandScheduler.getInstance().cancelAll();
    intakeSubsystem = new IntakeSubsystem();
  }

  @AfterEach
  void tearDown() {
    // Stop any running commands and disable the simulated DriverStation after each test.
    CommandScheduler.getInstance().cancelAll();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();

    // Close the subsystem to release its CAN motor controller so the next test can
    // construct a fresh IntakeSubsystem with the same CAN ID without an IllegalStateException.
    if (intakeSubsystem != null) {
      intakeSubsystem.close();
      intakeSubsystem = null;
    }
  }

  @Test
  void subsystemInitializes() {
    assertNotNull(intakeSubsystem);
  }

  /**
   * Full-flow test: driver trigger inputs -> IntakeCommand -> IntakeSubsystem -> simulated motor
   * output -> command end stops motor.
   */
  @Test
  void fullFlowIntakeInOutAndStop() {
    AtomicBoolean leftTrigger = new AtomicBoolean(false);
    AtomicBoolean rightTrigger = new AtomicBoolean(false);

    IntakeCommand command =
        new IntakeCommand(intakeSubsystem, leftTrigger::get, rightTrigger::get);

    // 1. Schedule command and run one scheduler cycle with no triggers pressed -> motor stopped.
    CommandScheduler.getInstance().schedule(command);
    CommandScheduler.getInstance().run();
    assertEquals(IntakeConstants.kIntakeOffSpeed, intakeSubsystem.getIntakeSpeed(), 1e-4);

    // 2. Press left trigger -> intake runs in.
    leftTrigger.set(true);
    CommandScheduler.getInstance().run();
    assertEquals(IntakeConstants.kIntakeInSpeed, intakeSubsystem.getIntakeSpeed(), 1e-4);

    // 3. Release left trigger, press right trigger -> intake runs out.
    leftTrigger.set(false);
    rightTrigger.set(true);
    CommandScheduler.getInstance().run();
    assertEquals(IntakeConstants.kIntakeOutSpeed, intakeSubsystem.getIntakeSpeed(), 1e-4);

    // 4. Cancel command -> end() stops the intake motor.
    CommandScheduler.getInstance().cancel(command);
    assertEquals(IntakeConstants.kIntakeOffSpeed, intakeSubsystem.getIntakeSpeed(), 1e-4);
  }

  // =========================================================================
  // Additional tests students should consider:
  // - What happens when BOTH leftTrigger and rightTrigger are pressed at the same time?
  //   (Verify leftTrigger takes priority as written in IntakeCommand.execute().)
  // - Does calling runIntakeIn(), runIntakeOut(), and stopIntake() directly on IntakeSubsystem
  //   set the expected motor speeds?
  // - If the command is interrupted by another command requiring IntakeSubsystem, does end(true)
  //   still stop the motor safely?
  // - Does IntakeCommand.isFinished() always return false during teleop?
  // =========================================================================
}
