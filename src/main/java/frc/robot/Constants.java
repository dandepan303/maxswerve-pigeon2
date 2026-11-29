// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import java.util.HashSet;
import java.util.List;
import java.util.Set;

public final class Constants {
  private Constants() {}

  public enum SparkModel { MAX, FLEX }

  public enum DriveMotor {
    NEO_VORTEX(6784),
    NEO(5676);

    public final double freeSpeedRpm;

    DriveMotor(double freeSpeedRpm) {
      this.freeSpeedRpm = freeSpeedRpm;
    }
  }

  public enum ThroughBore { V1, V2 }

  public record ModuleConfig(
      String name,
      int driveCanId, SparkModel driveSpark, DriveMotor driveMotor,
      int steerCanId, SparkModel steerSpark, ThroughBore steeringEncoder,
      double chassisOffsetDegrees, boolean driveInverted) {}

  public static final class DriveConstants {
    // Measure between steering axes, with the robot's front marked.
    public static final double kWheelBaseInches = Double.NaN; // Front to rear
    public static final double kTrackWidthInches = Double.NaN; // Left to right

    // Fill in the eight CAN IDs and verify the models on your robot. Leave the
    // chassis offsets unset until you can read the four angles on the dashboard.
    public static final ModuleConfig kFrontLeft = new ModuleConfig(
        "FrontLeft", -1, SparkModel.MAX, DriveMotor.NEO_VORTEX,
        -1, SparkModel.MAX, ThroughBore.V2, Double.NaN, false);
    public static final ModuleConfig kFrontRight = new ModuleConfig(
        "FrontRight", -1, SparkModel.MAX, DriveMotor.NEO_VORTEX,
        -1, SparkModel.MAX, ThroughBore.V2, Double.NaN, false);
    public static final ModuleConfig kRearLeft = new ModuleConfig(
        "RearLeft", -1, SparkModel.MAX, DriveMotor.NEO_VORTEX,
        -1, SparkModel.MAX, ThroughBore.V2, Double.NaN, false);
    public static final ModuleConfig kRearRight = new ModuleConfig(
        "RearRight", -1, SparkModel.MAX, DriveMotor.NEO_VORTEX,
        -1, SparkModel.MAX, ThroughBore.V2, Double.NaN, false);

    // This order is shared by kinematics, commands, telemetry, and odometry.
    public static final List<ModuleConfig> kModules =
        List.of(kFrontLeft, kFrontRight, kRearLeft, kRearRight);

    // Starting limits for the first tests on a stand and on the floor.
    public static final double kMaxSpeedMetersPerSecond = 0.5;
    public static final double kMaxAngularSpeed = 0.75; // rad/s

    public static String hardwareSetupError() {
      Set<Integer> sparkIds = new HashSet<>();
      for (ModuleConfig module : kModules) {
        for (int id : new int[] {module.driveCanId(), module.steerCanId()}) {
          if (id < 1 || id > 63) {
            return "Enter both SPARK CAN IDs (1-63) for " + module.name();
          }
          if (!sparkIds.add(id)) {
            return "Duplicate SPARK CAN ID " + id + " at " + module.name();
          }
        }
      }
      if (!Double.isFinite(kWheelBaseInches) || kWheelBaseInches <= 0
          || !Double.isFinite(kTrackWidthInches) || kTrackWidthInches <= 0) {
        return "Enter the measured wheelbase and track width in Constants.java";
      }
      if (ModuleConstants.kDrivingMotorPinionTeeth <= 0
          || ModuleConstants.kDrivingSpurGearTeeth <= 0
          || !Double.isFinite(ModuleConstants.kWheelDiameterMeters)
          || ModuleConstants.kWheelDiameterMeters <= 0) {
        return "Enter the installed drive gears and wheel diameter in Constants.java";
      }
      return "";
    }
  }

  public static final class ModuleConstants {
    public static final int kDrivingMotorPinionTeeth = 0; // Stock options: 12, 13, or 14
    public static final int kDrivingSpurGearTeeth = 22; // Stock 3-inch MAXSwerve
    public static final double kWheelDiameterMeters = 0.0762;

    // Stock wheel bevel gear: 45 teeth. Stock bevel pinion: 15 teeth.
    public static final double kDrivingMotorReduction =
        (45.0 * kDrivingSpurGearTeeth) / (kDrivingMotorPinionTeeth * 15.0);
  }

  public static final class GyroConstants {
    public static final int kPigeonCanId = -1; // Read from Phoenix Tuner X
    public static final String kPigeonCanBus = "rio"; // CANivore name, if used
  }

  public static final class OIConstants {
    public static final int kDriverControllerPort = 0;
    public static final double kDriveDeadband = 0.05;
  }
}
