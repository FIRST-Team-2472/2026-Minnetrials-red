# 2026-Minnetrials-red

FRC Team 2472 robot code for the 2026 Minnetrials (Red).

## Unit Tests

Unit tests use **JUnit 5** and WPILib simulation (`HAL.initialize(500, 0)` + `DriverStationSim`) so subsystems and commands can be tested on your computer without a physical roboRIO.

### First-Time Setup

1. **Install WPILib 2026** (includes Java 17, GradleRIO, and WPILib VS Code) if you haven't already.
2. **Clone the repository** and switch to your branch.
3. **Run an initial Gradle build/test** while connected to the internet so Gradle downloads the wrapper, WPILib, REVLib, and Phoenix 6 dependencies into your local cache:
   - **Windows (PowerShell / Command Prompt):**
     ```powershell
     .\gradlew test
     ```
   - **macOS / Linux / Git Bash:**
     ```bash
     ./gradlew test
     ```
   *(The first run may take a few minutes to download dependencies; subsequent runs are much faster.)*

### Running Tests

- **Run all unit tests:**
  ```powershell
  .\gradlew test
  ```
  *(Use `./gradlew test` on macOS/Linux/Git Bash.)*

- **Run a single test class:**
  ```powershell
  .\gradlew test --tests "frc.robot.subsystems.IntakeSubsystemTest"
  ```

- **Run from WPILib VS Code:**
  Open the Command Palette (`Ctrl+Shift+P` / `Cmd+Shift+P`) and run **`WPILib: Test Robot Code`**, or use the **Testing** sidebar (beaker icon) in VS Code.

- **View HTML test report:**
  After running tests, open `build/reports/tests/test/index.html` in a browser to see detailed pass/fail results and stack traces.

### Test Structure

- [IntakeSubsystemTest.java](src/test/java/frc/robot/subsystems/IntakeSubsystemTest.java) — Includes a full-flow test (`fullFlowIntakeInOutAndStop`) exercising `IntakeCommand` + `CommandScheduler` + `IntakeSubsystem`, plus comments for additional tests to add.
- [ElevatorSubsystemTest.java](src/test/java/frc/robot/subsystems/ElevatorSubsystemTest.java) — Scaffolding and comments for `ElevatorSubsystem` and `ElevatorCommand` tests.
- [TankDriveSubsystemTest.java](src/test/java/frc/robot/subsystems/TankDriveSubsystemTest.java) — Scaffolding and comments for `TankDriveSubsystem` and `TankDriveCommand` tests.
