// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static final class DriveConstants{
    //SparkMax
    public static final int kFrontLeftCanId = 1;
    public static final int kRearLeftCanId = 2;
    public static final int kFrontRightCanId = 3;
    public static final int kRearRightCanId = 4;

    public static final double kDeadband = 0.08;
    public static final double kMaxOutput = 0.25;
    public static final double kTurnMaxOutput = 0.125;
    public static final double kTurnSlewRate = 4.2; // units/second
    public static final double kForwardAccelSlewRate = 4.0; // units/second
    public static final double kForwardDecelSlewRate = 2.0; // units/second

    public static final double kWheelDiameterMeters = 0.082; //millimeters
    public static final double kGearRatio = 0.00; //motor rotations per wheel rotation calculate using Raptor frame
    public static final double kMaxSpeedMetersPerSec = 4.23;
    public static final double kTrackWidthMeters = 0.5906;

    // Rocking dampening
    public static final double kRockPitchRateThreshold = 60.0; // deg when dampening starts
    public static final double kRockMaxPitchRate = 150.0; // minimum speed factor
    public static final double kRockMinSpeedFactor = 0.5; // percentage of max speed at pitch

    // Wheel Slip Limiting (ABS)
    public static final double kSlipThreshold = 0.5; // m/s of wheels before robot starts limiting
    public static final double kSlipMaxExcess = 1.0; // m/s excess at minimum speed factor
    public static final double kSlipMinSpeedFactor = 0.7; // percentage of max speed at wheel slip

    //Amp Limits
    public static final int kDriveLimit = 40;
  }
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
  }

  private Constants() {}
}
