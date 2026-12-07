// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.ControllerConstants;
import frc.robot.commands.TankDriveCommand;
import frc.robot.commands.TestMoveForwardAutoCommand;
import frc.robot.subsystems.TankDriveSubsystem;

import com.pathplanner.lib.auto.AutoBuilder;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.button.CommandJoystick;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import com.pathplanner.lib.auto.AutoBuilder;

public class RobotContainer {

  private final CommandXboxController xboxController = new CommandXboxController(ControllerConstants.kDriverControllerPort);
  private final CommandJoystick leftJoystick = new CommandJoystick(0);
  private final CommandJoystick rightJoystick = new CommandJoystick(0);
  TankDriveSubsystem tankDriveSubsystem = new TankDriveSubsystem();
  TestMoveForwardAutoCommand testMoveForwardCMD;
  SendableChooser<Command> autoChooser;

  public RobotContainer() {
    initalizeAutos();
    configureBindings();

    autoChooser = AutoBuilder.buildAutoChooser();
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  private void initalizeAutos() {
    autoChooser = AutoBuilder.buildAutoChooser();
    autoChooser.addOption("Test Move Forward", new TestMoveForwardAutoCommand(tankDriveSubsystem));
    SmartDashboard.putData("Auto Chooser", autoChooser);
  }

  private void configureBindings() {
    tankDriveSubsystem.setDefaultCommand(new TankDriveCommand(tankDriveSubsystem, () -> leftJoystick.getY(), () -> rightJoystick.getX()));
  }

  public Command getAutonomousCommand() {
    return autoChooser.getSelected();
  }
}
