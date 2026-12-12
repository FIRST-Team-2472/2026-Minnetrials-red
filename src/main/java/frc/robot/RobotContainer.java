// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.commands.ElevatorCommand;
import frc.robot.subsystems.ElevatorSubsystem;
import frc.robot.commands.IntakeCommand;
import frc.robot.commands.IntakeInCommand;
import frc.robot.commands.IntakeOutCommand;
import frc.robot.commands.SetElevatorHeightAutoCommand;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.Constants.ControllerConstants;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.commands.TankDriveCommand;
import frc.robot.commands.TestMoveForwardAutoCommand;
import frc.robot.subsystems.TankDriveSubsystem;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

public class RobotContainer {
  private final CommandXboxController xboxController = new CommandXboxController(ControllerConstants.kDriverControllerPort);
  private final CommandJoystick leftJoystick = new CommandJoystick(ControllerConstants.kLeftJoystickPort);
  private final CommandJoystick rightJoystick = new CommandJoystick(ControllerConstants.kRightJoystickPort);

  private final TankDriveSubsystem tankDriveSubsystem = new TankDriveSubsystem();
  private final IntakeSubsystem intakeSubsystem = new IntakeSubsystem();
  private final ElevatorSubsystem elevatorSubsystem = new ElevatorSubsystem();

  SendableChooser<Command> autoChooser;

  public RobotContainer() {
    configureBindings();

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  private void configureBindings() {
    elevatorSubsystem.setDefaultCommand(new ElevatorCommand(elevatorSubsystem, () -> xboxController.getLeftY()));
    intakeSubsystem.setDefaultCommand(new IntakeCommand(intakeSubsystem, () -> xboxController.leftTrigger().getAsBoolean() , () -> xboxController.rightTrigger().getAsBoolean()));
    tankDriveSubsystem.setDefaultCommand(new TankDriveCommand(tankDriveSubsystem, () -> leftJoystick.getY(), () -> rightJoystick.getX()));
  }

  public Command getAutonomousCommand() {
    NamedCommands.registerCommand("runIntakeIn", new IntakeInCommand(intakeSubsystem));
    NamedCommands.registerCommand("runIntakeOut", new IntakeOutCommand(intakeSubsystem));
    NamedCommands.registerCommand("RaiseElevator", new SetElevatorHeightAutoCommand(elevatorSubsystem, ElevatorConstants.kAutoElevatorTargetHeight));
    NamedCommands.registerCommand("LowerElevatorToGround", new SetElevatorHeightAutoCommand(elevatorSubsystem, 0));
    autoChooser.addOption("Test Move Forward", new TestMoveForwardAutoCommand(tankDriveSubsystem));

    return autoChooser.getSelected();
  }
}