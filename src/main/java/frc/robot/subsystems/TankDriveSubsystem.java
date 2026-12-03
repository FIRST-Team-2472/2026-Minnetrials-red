package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.estimator.DifferentialDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.AccelLimiter;
import frc.robot.MotorPowerController;
import frc.robot.Constants.DrivetrainConstants;

public class TankDriveSubsystem extends SubsystemBase {
    private SparkMax leftMotor = new SparkMax(DrivetrainConstants.kLeftDriveMotorID, MotorType.kBrushless);
    private SparkMax rightMotor = new SparkMax(DrivetrainConstants.kRightDriveMotorID, MotorType.kBrushless);
    private Pigeon2 pigeon = new Pigeon2(0);
    private final double wheelDiameter = DrivetrainConstants.kWheelDiameter;

    private final MotorPowerController speedPowerController = new MotorPowerController(0.33, 0, 0, 2, 0, 0, 1);
    private final AccelLimiter accelLimiter = new AccelLimiter(0.02, 0.01);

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
    }

    private double getRightMetersTraveled() {
        return rightMotor.getEncoder().getPosition() * wheelDiameter * Math.PI / DrivetrainConstants.kGearReduction;
    }

    private double getLeftMetersTraveled() {
        return leftMotor.getEncoder().getPosition() * wheelDiameter * Math.PI / DrivetrainConstants.kGearReduction;
    }

    public void drive(double drivePower, double turnPower) {
        drivePower = accelLimiter.calculate(speedPowerController.calculate(drivePower * DrivetrainConstants.speedPercentage, getSpeedMeters()));
        turnPower *= DrivetrainConstants.speedPercentage;
        SmartDashboard.putNumber("Wanted Speed m/s", drivePower * DrivetrainConstants.speedPercentage);
        SmartDashboard.putNumber("Speed Error", drivePower * DrivetrainConstants.speedPercentage - getSpeedMeters());
        leftMotor.set(drivePower - turnPower);
        rightMotor.set(drivePower + turnPower);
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

    public double getSpeedMeters() {
        double leftVelocity = leftMotor.getEncoder().getVelocity();
        double rightVelocity = rightMotor.getEncoder().getVelocity();

        return (leftVelocity + rightVelocity) / 2 / DrivetrainConstants.kGearReduction * (wheelDiameter * Math.PI) / 60;
    }

    @Override
    public void periodic() {
        poseEstimator.update(
            getRotation(), 
            getLeftMetersTraveled(), 
            getRightMetersTraveled());
        SmartDashboard.putNumber("Real Speed m/s", getSpeedMeters());
    }
}