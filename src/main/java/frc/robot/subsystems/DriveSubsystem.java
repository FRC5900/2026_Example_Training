package frc.robot.subsystems;

import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
// import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveKinematics;
import edu.wpi.first.math.kinematics.DifferentialDriveWheelSpeeds;
import edu.wpi.first.math.kinematics.DifferentialDriveOdometry;

import com.studica.frc.AHRS;

import frc.robot.Constants;

public class DriveSubsystem extends SubsystemBase {
    
    // SparkMax (plural)
    private final SparkMax m_frontLeft = 
        new SparkMax(Constants.DriveConstants.kFrontLeftCanId, MotorType.kBrushless);
    private final SparkMax m_rearLeft = 
        new SparkMax(Constants.DriveConstants.kRearLeftCanId, MotorType.kBrushless);
    private final SparkMax m_frontRight = 
        new SparkMax(Constants.DriveConstants.kFrontRightCanId, MotorType.kBrushless);
    private final SparkMax m_rearRight = 
        new SparkMax(Constants.DriveConstants.kRearRightCanId, MotorType.kBrushless);

    private final DifferentialDrive m_drive;

    // NEO encoders
    private final RelativeEncoder m_frontLeftEncoder = m_frontLeft.getEncoder();
    private final RelativeEncoder m_frontRightEncoder = m_frontRight.getEncoder();
    private final RelativeEncoder m_rearLeftEncoder = m_rearLeft.getEncoder();
    private final RelativeEncoder m_rearRightEncoder = m_rearRight.getEncoder();

    // Gyro
    private final AHRS m_gyro = new AHRS(AHRS.NavXComType.kMXP_SPI);

    private final DifferentialDriveKinematics m_kinematics = 
        new DifferentialDriveKinematics(Constants.DriveConstants.kTrackWidthMeters);

    public DriveSubsystem() {

        SparkMaxConfig driveConfig = new SparkMaxConfig();
        driveConfig.idleMode(IdleMode.kBrake);
        m_frontLeft.configure(driveConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        m_rearLeft.configure(driveConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        m_frontRight.configure(driveConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        m_rearRight.configure(driveConfig, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);

        m_drive = 
            new DifferentialDrive(
                left -> {
                    m_frontLeft.set(left);
                    m_rearLeft.set(left);
                },
                right -> {
                    m_frontRight.set(-right);
                    m_rearRight.set(-right);
            });
        m_drive.setSafetyEnabled(false);

        m_gyro.reset();

        m_frontLeftEncoder.setPosition(0.0);
        m_frontRightEncoder.setPosition(0.0);
    }

    private double leftDistanceMeters() {
        return m_frontLeftEncoder.getPosition()
            * (Math.PI * Constants.DriveConstants.kWheelDiameterMeters)
            / Constants.DriveConstants.kGearRatio;
    }

    private double rightDistanceMeters() {
        return m_frontRightEncoder.getPosition()
            * (Math.PI * Constants.DriveConstants.kWheelDiameterMeters)
            / Constants.DriveConstants.kGearRatio;
    }

    private double leftVelocityMetersPerSec() {
        return (m_frontLeftEncoder.getVelocity() / 60.0)
            * (Math.PI * Constants.DriveConstants.kWheelDiameterMeters)
            / Constants.DriveConstants.kGearRatio;
    }

    private double rightVelocityMetersPerSec() {
        return (m_frontRightEncoder.getVelocity() / 60.0)
            * (Math.PI * Constants.DriveConstants.kWheelDiameterMeters)
            / Constants.DriveConstants.kGearRatio;
    }
    
    // multiplies speeds down when rocked
    private double getRockingSpeedFactor() {
        double pitchRate = Math.abs(m_gyro.getRawGyroY());
        if (pitchRate <= Constants.DriveConstants.kRockPitchRateThreshold)
            return 1.0;
        if (pitchRate >= Constants.DriveConstants.kRockMaxPitchRate)
            return Constants.DriveConstants.kRockMinSpeedFactor;
        double t = (pitchRate - Constants.DriveConstants.kRockPitchRateThreshold) / (Constants.DriveConstants.kRockMaxPitchRate - Constants.DriveConstants.kRockPitchRateThreshold);
        return 1.0 - t * (1.0 - Constants.DriveConstants.kRockMinSpeedFactor);
    }

    // multiplies speeds down when wheels are slipping
    private double getWheelSlipSpeedFactor() {
        double wheelSpeed = Math.abs((leftVelocityMetersPerSec() + rightVelocityMetersPerSec()) / 2.0);
        double imuSpeed = Math.abs(m_gyro.getVelocityX());
        double excess = wheelSpeed - imuSpeed;
        if (excess <= Constants.DriveConstants.kSlipThreshold) 
            return 1.0;
        if (excess >= Constants.DriveConstants.kSlipMaxExcess) 
            return Constants.DriveConstants.kSlipMinSpeedFactor;
        double t = (excess - Constants.DriveConstants.kSlipMaxExcess) / (Constants.DriveConstants.kSlipMaxExcess - Constants.DriveConstants.kSlipThreshold);
        return 1.0 - t * (1.0 - Constants.DriveConstants.kSlipMinSpeedFactor);
    }

    public void arcadeDrive(double forward, double turn) {
        m_drive.arcadeDrive(forward, -turn, true);
    }

    public ChassisSpeeds getRobotRelativeSpeeds(){
        DifferentialDriveWheelSpeeds ws =
            new DifferentialDriveWheelSpeeds(
                leftVelocityMetersPerSec(),
                -rightVelocityMetersPerSec());

        return m_kinematics.toChassisSpeeds(ws);
    }

        public void driveRobotRelative(ChassisSpeeds speeds) {
            DifferentialDriveWheelSpeeds wheelSpeeds =
                m_kinematics.toWheelSpeeds(speeds);

            double leftPercent =
                wheelSpeeds.leftMetersPerSecond
                    / Constants.DriveConstants.kMaxSpeedMetersPerSec;

            double rightPercent =
                wheelSpeeds.rightMetersPerSecond
                    / Constants.DriveConstants.kMaxSpeedMetersPerSec;

            leftPercent = MathUtil.clamp(leftPercent, -1.0, 1.0);
            rightPercent = MathUtil.clamp(rightPercent, -1.0, 1.0);

            m_drive.tankDrive(leftPercent, rightPercent, false);
        }

        private Rotation2d getHeadingRotation2d() {
            return Rotation2d.fromDegrees(-m_gyro.getYaw());
        }

        public double getHeading() {
            return -m_gyro.getYaw();
        }
}
