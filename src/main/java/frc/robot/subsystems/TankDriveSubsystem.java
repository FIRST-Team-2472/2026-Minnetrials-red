package frc.robot.subsystems;

import static edu.wpi.first.units.Units.RadiansPerSecond;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPLTVController;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.AccelLimiter;
import frc.robot.Constants.DrivetrainConstants;

public class TankDriveSubsystem extends SubsystemBase {
    private SparkMax leftMotor = new SparkMax(DrivetrainConstants.kLeftDriveMotorID, MotorType.kBrushless);
    private SparkMax rightMotor = new SparkMax(DrivetrainConstants.kRightDriveMotorID, MotorType.kBrushless);
    private Pigeon2 pigeon = new Pigeon2(DrivetrainConstants.kPigeonID);

    private final double wheelDiameter = DrivetrainConstants.kWheelDiameter;

    private final AccelLimiter leftAccelLimiter = new AccelLimiter(0.05, 0.025);
    private final AccelLimiter rightAccelLimiter = new AccelLimiter(0.05, 0.025);

    DifferentialDriveKinematics kinematics = new DifferentialDriveKinematics(DrivetrainConstants.kTrackWidth);
    DifferentialDrivePoseEstimator poseEstimator;

    public TankDriveSubsystem() {
        SparkMaxConfig leftConfig = new SparkMaxConfig();
        SparkMaxConfig rightConfig = new SparkMaxConfig();

        leftConfig.smartCurrentLimit(35);
        leftConfig.idleMode(IdleMode.kBrake);
        leftConfig.inverted(false);

        rightConfig.smartCurrentLimit(35);
        rightConfig.idleMode(IdleMode.kBrake);
        rightConfig.inverted(true);

        leftMotor.configure(leftConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        rightMotor.configure(rightConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        poseEstimator = new DifferentialDrivePoseEstimator(kinematics, pigeon.getRotation2d(), getLeftMetersTraveled(), getRightMetersTraveled(), new Pose2d());


        RobotConfig robotConfig = null;

        try {
            robotConfig = RobotConfig.fromGUISettings();
        } catch (Exception e) {
            e.printStackTrace();
        }

        AutoBuilder.configure(
            this::getPosition, 
            this::setPosition, 
            this::getCurrentChassisSpeeds, 
            (speeds, feedForward) -> driveWithChassisSpeeds(speeds), 
            new PPLTVController(0.02), 
            robotConfig, 
            () -> {
                if (DriverStation.getAlliance().isPresent()) {
                    return DriverStation.getAlliance().get() == DriverStation.Alliance.Blue;
                }
                return false;
            }, 
            this);
    }

    private double getRightMetersTraveled() {
        return rightMotor.getEncoder().getPosition() * wheelDiameter * Math.PI / DrivetrainConstants.kGearReduction;
    }

    private double getLeftMetersTraveled() {
        return leftMotor.getEncoder().getPosition() * wheelDiameter * Math.PI / DrivetrainConstants.kGearReduction;
    }

    public void drive(double drivePower, double turnPower) {
        leftMotor.set(leftAccelLimiter.calculate((drivePower - turnPower) * DrivetrainConstants.kSpeedPercentage));
        rightMotor.set(rightAccelLimiter.calculate((drivePower + turnPower) * DrivetrainConstants.kSpeedPercentage));
        SmartDashboard.putNumber("Speed Error", drivePower * DrivetrainConstants.kMaxSpeed - getSpeedMeters());
        SmartDashboard.putNumber("Wanted Speed m/s", drivePower * DrivetrainConstants.kMaxSpeed);
    }

    public void driveWithChassisSpeeds(ChassisSpeeds chassisSpeeds) {
        double forwardPower = MathUtil.clamp(chassisSpeeds.vxMetersPerSecond / DrivetrainConstants.kMaxSpeed, -1, 1);
        double turnPower = MathUtil.clamp(chassisSpeeds.omegaRadiansPerSecond / DrivetrainConstants.kMaxAngularVelocityRadiansPerSecond, -1, 1);
        drive(forwardPower, turnPower);
    }

    public Pose2d getPosition() {
        return poseEstimator.getEstimatedPosition();
    }

    public void setPosition(Pose2d pose) {
        poseEstimator.resetPose(pose);
    }

    public Rotation2d getRotation() {
        return new Rotation2d(pigeon.getRotation2d().getRadians());
    }

    public double getRotationSpeed() {
        return pigeon.getAngularVelocityZWorld().getValue().in(RadiansPerSecond);
    }

    public ChassisSpeeds getCurrentChassisSpeeds(){
        DifferentialDriveWheelSpeeds wheelSpeeds = new DifferentialDriveWheelSpeeds(getLeftSpeed(), getRightSpeed());
        return kinematics.toChassisSpeeds(wheelSpeeds);
    }

    public double getSpeedMeters() {
        double leftVelocity = leftMotor.getEncoder().getVelocity();
        double rightVelocity = rightMotor.getEncoder().getVelocity();

        return (leftVelocity + rightVelocity) / 2 / DrivetrainConstants.kGearReduction * (wheelDiameter * Math.PI) / 60;
    }

    private double getRightSpeed() {
        return rightMotor.getEncoder().getVelocity() * wheelDiameter * Math.PI / DrivetrainConstants.kGearReduction / 60;
    }

    private double getLeftSpeed() {
        return leftMotor.getEncoder().getVelocity() * wheelDiameter * Math.PI / DrivetrainConstants.kGearReduction / 60;
    }

    @Override
    public void periodic() {
        poseEstimator.update(
            getRotation(), 
            getLeftMetersTraveled(), 
            getRightMetersTraveled());
        SmartDashboard.putNumber("Real Speed m/s", getSpeedMeters());
        SmartDashboard.putNumber("Left Speed m/s", getLeftSpeed());
        SmartDashboard.putNumber("Right Speed m/s", getRightSpeed());
        SmartDashboard.putNumber("Left Distance", getLeftMetersTraveled());
        SmartDashboard.putNumber("Right Distance", getRightMetersTraveled());
    }
}