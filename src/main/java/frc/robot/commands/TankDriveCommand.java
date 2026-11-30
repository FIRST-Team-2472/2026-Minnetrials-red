package frc.robot.commands;

import java.util.function.Supplier;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.DrivetrainConstants;
import frc.robot.extra.AccelLimiter;
import frc.robot.extra.MotorPowerController;
import frc.robot.subsystems.TankDriveSubsystem;

public class TankDriveCommand extends Command {
    TankDriveSubsystem tankDriveSubsystem;
    Supplier<Double> leftJoystick, rightJoystick;
    MotorPowerController speedPowerController;
    AccelLimiter speedAccelLimiter;
    Supplier<Boolean> yButton;
    Supplier<Boolean> xButton;
    int phase = 0;
    Timer timer = new Timer();
    final double kMaxSpeed = Constants.DrivetrainConstants.kMaxSpeed;

    public TankDriveCommand(TankDriveSubsystem tankDriveSubsystem, Supplier<Double> leftJoystick,
            Supplier<Double> rightJoystick, Supplier<Boolean> yButton, Supplier<Boolean> xButton) {
        this.tankDriveSubsystem = tankDriveSubsystem;
        this.leftJoystick = leftJoystick;
        this.rightJoystick = rightJoystick;
        this.yButton = yButton;
        this.xButton = xButton;
        addRequirements(tankDriveSubsystem);

        speedAccelLimiter = new AccelLimiter(0.02, 0.1);
        speedPowerController = new MotorPowerController(0, 0, 0, 0, 0, 0, 0);
    }

    @Override
    public void initialize() {
        timer.start();
        phase = 1;
    }

    @Override
    public void execute() {
        double drivePower = leftJoystick.get();
        double turnPower = rightJoystick.get();
        double tx = tankDriveSubsystem.getTagTX();
        double ta = tankDriveSubsystem.getTagTA();
        double id = tankDriveSubsystem.getTagID();
        double direction = tx / Math.abs(tx); // either 1 or -1 always

        if (yButton.get() && ta > 0 && (id == 9 || id == 7 || id == 4 || id == 2) && timer.hasElapsed(4)) {

            if (Math.abs(tx) > 0.5) {

                if (phase == 1) {

                    tankDriveSubsystem.drive(0, direction * DrivetrainConstants.kAutoTurnSpeed);

                    if (Math.abs(tx) < 0.5) {
                        tankDriveSubsystem.drive(0, 0);
                        phase = 2;
                    }

                }

                else if (phase == 2) {
                    tankDriveSubsystem.drive(DrivetrainConstants.kAutoAlignSpeed, 0);

                    if (ta >= 3) {
                        tankDriveSubsystem.drive(0, 0);
                        phase = 3;
                    }

                }

                else if (phase == 
                3) {
                    tankDriveSubsystem.drive(0, direction * DrivetrainConstants.kAutoTurnSpeed);
                    if (Math.abs(tx) < 0.5) {
                        tankDriveSubsystem.drive(0, 0);
                        timer.restart();
                        phase = 1;
                    }

                }
            } else if (ta < 3) {
                tankDriveSubsystem.drive(DrivetrainConstants.kAutoAlignSpeed, 0);
                if (ta >= 3) {
                    tankDriveSubsystem.drive(0, 0);
                    timer.restart();
                }
            }

        } else if (xButton.get() && ta > 0 && (id == 9 || id == 7 || id == 4 || id == 2)) {
            if (Math.abs(tx) > 0.5) {
                tankDriveSubsystem.drive(0, direction * DrivetrainConstants.kAutoTurnSpeed);
            }
            tankDriveSubsystem.drive(0, 0);
        } else {

            if (Math.abs(drivePower) < ControllerConstants.kDeadband) {
                drivePower = 0;
            }

            if (Math.abs(turnPower) < ControllerConstants.kDeadband) {
                turnPower = 0;
            }

            if (drivePower == 0) {
                speedPowerController.calculate(drivePower * kMaxSpeed, -tankDriveSubsystem.getSpeedMeters());
            } else {
                drivePower = speedPowerController.calculate(drivePower * kMaxSpeed,
                        -tankDriveSubsystem.getSpeedMeters());
            }

            tankDriveSubsystem.drive(drivePower, turnPower);
        }

    }

    @Override
    public void end(boolean isInterrupted) {
        tankDriveSubsystem.drive(0, 0);
    }

    @Override
    public boolean isFinished() {
        return false;
    }
}