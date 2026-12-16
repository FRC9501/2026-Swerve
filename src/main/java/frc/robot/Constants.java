// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.util.Units;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class Constants {
  public static class OperatorConstants {
    public static final double kJoystickDeadBand = 0.1;
    public static final int kDriverControllerPort = 0;
  }

  public static double setMaxOutput(double output, double maxOutput){
    return Math.min(maxOutput, Math.max(-maxOutput, output));
  }

  public static final int motorMaxCurrent = 80;
  public static final double motorMaxOutput = 0.8 * 12;

  public static class ModuleConstants {
    public static final double pidRangeMin = -180;
    public static final double pidRangeMax = 180;

    public static final double wheelDiameterMeters = Units.inchesToMeters(4);

    public static final double driveGearRatio = 1 / 5.83;
    public static final double turningGearRatio = 1.0 / (288 / 15);

    public static final double driveVelocityConversionFactor = 
    1 / driveGearRatio * wheelDiameterMeters * Math.PI;

    public static final double drivePositionConversionFactor = 
    driveGearRatio * wheelDiameterMeters * Math.PI;

    public static final double driveEncoderRotMeterPerSec = driveGearRatio * Math.PI * wheelDiameterMeters;
    public static final double driveEncoderRotMeter = driveGearRatio * Math.PI * wheelDiameterMeters;
    public static final double turningEncoderRotRadPerSec = turningGearRatio * 2 * Math.PI;
    public static final double driveEncoderRotMeterPerMin = driveEncoderRotMeterPerSec * 60;
    public static final double driveEncoderRotRadPerMin = turningEncoderRotRadPerSec * 60;

    public static final double kLengthModuleDistance = Units.inchesToMeters(21);
    public static final double kWidthModuleDistance = Units.inchesToMeters(23);

    public static SwerveDriveKinematics swerveKinematics = new SwerveDriveKinematics(
      new Translation2d(kLengthModuleDistance/2, kWidthModuleDistance/2),
      new Translation2d(kLengthModuleDistance/2, -kWidthModuleDistance/2),
      new Translation2d(-kLengthModuleDistance/2, kWidthModuleDistance/2),
      new Translation2d(-kLengthModuleDistance/2, -kWidthModuleDistance/2)
    );

    public static final double turningPIDController_kP = 0.013;
    public static final double turningPIDController_kI = 0;
    public static final double turningPIDController_kD = 0.0001;
    public static final double turningPIDController_kC = 0.015;

    public static final double drivePIDntroller_kP = 0;
    public static final double drivePIDController_kI = 0;
    public static final double drivePIDController_kD = 0;

    public static final double driveFeedforward_kS = 0.13;
    public static final double driveFeedforward_kV = 2;
  }

  public class SwerveConstants {
    public static final int leftFrontDrive_ID = 1;
    public static final int leftBackDrive_ID = 2;
    public static final int rightFrontDrive_ID = 4;
    public static final int rightBackDrive_ID = 3;

    public static final int leftFrontTurning_ID = 5;
    public static final int leftBackTurning_ID = 6;
    public static final int rightFrontTurning_ID = 8;
    public static final int rightBackTurning_ID = 7;

    public static final int leftFrontAbsolutedEncoder_ID = 41;
    public static final int leftBackAbsolutedEncoder_ID = 42;
    public static final int rightFrontAbsolutedEncoder_ID = 44;
    public static final int rightBackAbsolutedEncoder_ID = 43;

    public static final double leftFrontOffset = 0.176514;
    public static final double leftBackOffset = 0.009766;
    public static final double rightFrontOffset = 0.103516;
    public static final double rightBackOffset = 0.395752;

    public static final int gyro_ID = 55;

    public static final double pathingMoving_kP = 5;
    public static final double pathingMoving_kI = 0;
    public static final double pathingMoving_kD = 0;

    public static final double pathingtheta_kP = 0.8;
    public static final double pathingtheta_kI = 0;
    public static final double pathingtheta_kD = 0;

    public static final double maxDriveSpeed_MeterPerSecond = 5.5;
    public static final double maxAngularVelocity_Angle = 600;

    public static final double kLengthModuleDistance = Units.inchesToMeters(21);
    public static final double kWidthModuleDistance = Units.inchesToMeters(23);

    public static SwerveDriveKinematics swerveKinematics = new SwerveDriveKinematics(
      new Translation2d(kLengthModuleDistance/2, kWidthModuleDistance/2),
      new Translation2d(kLengthModuleDistance/2, -kWidthModuleDistance/2),
      new Translation2d(-kLengthModuleDistance/2, kWidthModuleDistance/2),
      new Translation2d(-kLengthModuleDistance/2, -kWidthModuleDistance/2)
    );
  }

  public static class ShooterListConstants{
    public static final InterpolatingDoubleTreeMap flyWheelSpeedMap_HUB = new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap flyWheelSpeedMap_Home = new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap hoodAngleMap_HUB = new InterpolatingDoubleTreeMap();
    public static final InterpolatingDoubleTreeMap hoodAngleMap_Home = new InterpolatingDoubleTreeMap();
    
    static{
      //HUB
      //Distance, Speed
      flyWheelSpeedMap_HUB.put(0.0, 0.0);
      //Distance, Angle
      hoodAngleMap_HUB.put(0.0, 0.0);
      

      //Home
      //Distance, Speed
      flyWheelSpeedMap_Home.put(0.0, 0.0);
      //Distance, Angle
      hoodAngleMap_Home.put(0.0, 0.0);
    }

  }

  public static class ShooterConstants{
    public static final double indexer_kAcceleration = 500.0;
    public static final double indexer_kJerk = 1200.0;
  }

  public static class ConveyorConstants{
    public static final double conveyor_kAcceleration = 500.0;
    public static final double conveyor_kJerk = 1200.0;
  }

  public static class IntakeConstants {
    public static final double rack_kCuriseVelocity = 46.0;
    public static final double rack_kAcceleration = 148.0;
    public static final double rack_kJerk = 900.0;

    public static final double wheel_kAcceleration = 500.0;
    public static final double wheel_kJerk = 1200.0;
  }

  public static class VisionConstants{
     //meter
    public static final double left_CamtoRobot_TranslationX = 0.245;
    public static final double left_CamtoRobot_TranslationY = 0.2825;
    public static final double left_CamtoRobot_TranslationZ = 0.2237;
    public static final double right_CamtoRobot_TranslationX = 0.245;
    public static final double right_CamtoRobot_TranslationY = -0.2825;
    public static final double right_CamtoRobot_TranslationZ = 0.2237;

    //degree
    public static final double left_CamtoRobot_Pitch = 0;
    public static final double left_CamtoRobot_Roll = 30;
    public static final double left_CamtoRobot_Yaw = 45;
    public static final double right_CamtoRobot_Pitch = 0;
    public static final double right_CamtoRobot_Roll = 30;
    public static final double right_CamtoRobot_Yaw = -45;
  }

  public static class FieldConstants {
    public static final double hub_TranslationX_Blue = Units.inchesToMeters(182.11);
    public static final double hub_TranslationY_Blue = Units.inchesToMeters(158.84);
    public static final double hub_TranslationX_Red = Units.inchesToMeters(471.11);
    public static final double hub_TranslationY_Red = Units.inchesToMeters(158.84);
    public static final double home_TranslationX_Blue = Units.inchesToMeters(72.05);
    public static final double home_TranslationX_Red = Units.inchesToMeters(579.17);
    public static final double allianceZone_TranslationX_Blue = Units.inchesToMeters(159.91);
    public static final double allianceZone_TranslationX_Red = Units.inchesToMeters(491.31);
    public static final double degreeError = -6;
  }
}