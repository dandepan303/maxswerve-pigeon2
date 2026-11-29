// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.hal.FRCNetComm.tInstances;
import edu.wpi.first.hal.FRCNetComm.tResourceType;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.DriveConstants;
import frc.robot.Constants.GyroConstants;
import frc.robot.Constants.ModuleConfig;

public class DriveSubsystem extends SubsystemBase {
  private final MAXSwerveModule[] modules;
  private final SwerveDriveKinematics kinematics;
  private final String setupError;

  private final Pigeon2 pigeon;
  private final StatusSignal<Angle> pigeonYaw;
  private final Field2d field = new Field2d();
  private SwerveDriveOdometry odometry;
  private Rotation2d heading = Rotation2d.kZero;
  private Rotation2d driverHeadingZero = Rotation2d.kZero;
  private boolean gyroReady;
  private boolean headingInitialized;
  private boolean needsOdometryRebase = true;
  private boolean feedbackAvailable;

  public DriveSubsystem() {
    String error = DriveConstants.hardwareSetupError();
    if (error.isEmpty()) {
      modules = DriveConstants.kModules.stream().map(MAXSwerveModule::new)
          .toArray(MAXSwerveModule[]::new);
      double halfWheelbase = Units.inchesToMeters(DriveConstants.kWheelBaseInches) / 2;
      double halfTrackWidth = Units.inchesToMeters(DriveConstants.kTrackWidthInches) / 2;
      kinematics = new SwerveDriveKinematics(
          new Translation2d(halfWheelbase, halfTrackWidth),
          new Translation2d(halfWheelbase, -halfTrackWidth),
          new Translation2d(-halfWheelbase, halfTrackWidth),
          new Translation2d(-halfWheelbase, -halfTrackWidth));
      error = getModuleSetupError();
    } else {
      modules = new MAXSwerveModule[0];
      kinematics = null;
    }
    setupError = error;

    if (GyroConstants.kPigeonCanId >= 0 && GyroConstants.kPigeonCanId <= 62) {
      CANBus bus = GyroConstants.kPigeonCanBus.equals("rio")
          ? CANBus.roboRIO() : new CANBus(GyroConstants.kPigeonCanBus);
      pigeon = new Pigeon2(GyroConstants.kPigeonCanId, bus);
      pigeonYaw = pigeon.getYaw(false);
    } else {
      pigeon = null;
      pigeonYaw = null;
    }

    SmartDashboard.putData("Swerve/Field", field);
    if (!setupError.isEmpty()) {
      DriverStation.reportWarning("Drivetrain outputs inhibited: " + setupError, false);
    }
    HAL.report(tResourceType.kResourceType_RobotDrive, tInstances.kRobotDriveSwerve_MaxSwerve);
  }

  private String getModuleSetupError() {
    for (MAXSwerveModule module : modules) {
      if (!module.getConfigurationError().isEmpty()) {
        return module.getConfigurationError();
      }
    }
    for (ModuleConfig config : DriveConstants.kModules) {
      if (!Double.isFinite(config.chassisOffsetDegrees())) {
        return "Measure the chassis offset for " + config.name() + " while disabled";
      }
    }
    return "";
  }

  @Override
  public void periodic() {
    feedbackAvailable = modules.length > 0;
    for (MAXSwerveModule module : modules) {
      feedbackAvailable &= module.readFeedback();
      module.publishTelemetry();
    }
    readHeading();
    updateOdometry();

    SmartDashboard.putBoolean("Swerve/DriveReady", isDriveReady());
    SmartDashboard.putBoolean("Swerve/GyroReady", gyroReady);
    SmartDashboard.putBoolean("Swerve/OdometryReady", odometry != null && !needsOdometryRebase);
    SmartDashboard.putNumber("Swerve/PigeonYawDeg", heading.getDegrees());
    SmartDashboard.putNumber("Swerve/DriverHeadingDeg", heading.minus(driverHeadingZero).getDegrees());
    String status = setupError;
    if (status.isEmpty()) {
      status = feedbackAvailable ? "Ready for robot-relative drive" : "Waiting for SPARK feedback";
    }
    SmartDashboard.putString("Swerve/Status", status);
    field.setRobotPose(getPose());
  }

  private void readHeading() {
    if (pigeonYaw == null) {
      return;
    }
    // Phoenix reports yaw in degrees, counterclockwise positive like WPILib.
    pigeonYaw.refresh();
    double yawDegrees = pigeonYaw.getValueAsDouble();
    gyroReady = pigeonYaw.getStatus().isOK() && Double.isFinite(yawDegrees);
    if (gyroReady) {
      heading = Rotation2d.fromDegrees(yawDegrees);
      if (!headingInitialized) {
        driverHeadingZero = heading;
        headingInitialized = true;
      }
    }
  }

  private void updateOdometry() {
    if (!isDriveReady() || !gyroReady) {
      needsOdometryRebase = true;
      return;
    }
    SwerveModulePosition[] positions = getModulePositions();
    if (odometry == null) {
      odometry = new SwerveDriveOdometry(kinematics, heading, positions);
    } else if (needsOdometryRebase) {
      // Wheel travel during a feedback interruption cannot be assigned a reliable pose.
      odometry.resetPosition(heading, positions, odometry.getPoseMeters());
    } else {
      odometry.update(heading, positions);
    }
    needsOdometryRebase = false;
  }

  private SwerveModulePosition[] getModulePositions() {
    return new SwerveModulePosition[] {
        modules[0].getPosition(), modules[1].getPosition(),
        modules[2].getPosition(), modules[3].getPosition()
    };
  }

  private boolean isDriveReady() {
    return setupError.isEmpty() && feedbackAvailable;
  }

  public boolean isGyroReady() {
    return gyroReady;
  }

  public Pose2d getPose() {
    return odometry == null ? Pose2d.kZero : odometry.getPoseMeters();
  }

  public void resetOdometry(Pose2d pose) {
    if (odometry != null && !needsOdometryRebase) {
      odometry.resetPosition(heading, getModulePositions(), pose);
    }
  }

  /** Calibrates the driver's forward direction while keeping the field pose frame. */
  public void zeroHeading() {
    if (gyroReady) {
      driverHeadingZero = heading;
    }
  }

  /** Drives from normalized joystick inputs. Positive X is forward, Y left, and omega CCW. */
  public void drive(double xSpeed, double ySpeed, double rot, boolean fieldRelative) {
    if (!isDriveReady() || (fieldRelative && !gyroReady)) {
      stop();
      return;
    }
    double vx = xSpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double vy = ySpeed * DriveConstants.kMaxSpeedMetersPerSecond;
    double omega = rot * DriveConstants.kMaxAngularSpeed;
    ChassisSpeeds robotSpeeds = fieldRelative
        ? ChassisSpeeds.fromFieldRelativeSpeeds(vx, vy, omega, heading.minus(driverHeadingZero))
        : new ChassisSpeeds(vx, vy, omega);
    setModuleStates(kinematics.toSwerveModuleStates(robotSpeeds));
  }

  public void setModuleStates(SwerveModuleState[] states) {
    if (!isDriveReady() || !DriverStation.isEnabled()) {
      stop();
      return;
    }
    SwerveDriveKinematics.desaturateWheelSpeeds(states, DriveConstants.kMaxSpeedMetersPerSecond);
    for (int i = 0; i < modules.length; i++) {
      modules[i].setDesiredState(states[i]);
    }
  }

  public void setX() {
    setModuleStates(new SwerveModuleState[] {
        new SwerveModuleState(0, Rotation2d.fromDegrees(45)),
        new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
        new SwerveModuleState(0, Rotation2d.fromDegrees(-45)),
        new SwerveModuleState(0, Rotation2d.fromDegrees(45))
    });
  }

  public void stop() {
    for (MAXSwerveModule module : modules) {
      module.stop();
    }
  }
}
