package frc.robot;

import edu.wpi.first.math.util.Units;

public final class Constants {
  public static class ControllerConstants {
    public static final int kDriverControllerPort = 0;
    public static final int kLeftJoystickPort = 1;
    public static final int kRightJoystickPort = 2;
    public static final double kXboxDeadband = 0.05;
    public static final double kJoystickDeadband = 0.15;
  }
  
  public static class IntakeConstants {
    public static final int kIntakeID = 3;
    public static final double kIntakeInSpeed = 0.2;
    public static final double kIntakeOutSpeed = -0.2;
    public static final double kIntakeOffSpeed = 0;
  }

  public static class ElevatorConstants {
    public static final int kMaxHeight = 35;
    public static final double kMaxInclineSpeed = 0.2;
    public static final double kMaxDeclineSpeed = -0.2;
    public static final double kMaxAccel = 0.2;
    public static final int kMotorID = 55;
    public static final int kGearReduction = 9;
    public static final double kWinchDiameter = 0.75;
  }
  public static class DrivetrainConstants {
    public static final int kLeftDriveMotorID = 2;
    public static final int kRightDriveMotorID = 1;
    public static final int kPigeonID = 41;
    public static final double kWheelDiameter = Units.inchesToMeters(6);
    public static final double kTrackWidth = Units.inchesToMeters(22.5);
    public static final int kGearReduction = 12;
    public static final double kMaxSpeed = 3.2;
    public static final double kMaxAngularVelocityRadiansPerSecond = 2 * Math.PI;
    public static final double kSpeedPercentage = 0.8; // percentage of max speed to use for driving, 1 = 100%
  }
}

//make it stop before 60in // ok 67
