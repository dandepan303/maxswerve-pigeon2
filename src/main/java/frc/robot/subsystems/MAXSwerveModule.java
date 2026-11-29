// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.AbsoluteEncoder;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.Configs;
import frc.robot.Constants.ModuleConfig;
import frc.robot.Constants.SparkModel;

public class MAXSwerveModule {
  private final String name;
  private final SparkBase driveSpark;
  private final SparkBase steerSpark;
  private final RelativeEncoder driveEncoder;
  private final AbsoluteEncoder steerEncoder;
  private final SparkClosedLoopController driveController;
  private final SparkClosedLoopController steerController;
  private final Rotation2d chassisOffset;
  private final String configurationError;

  private double absoluteAngleRadians;
  private double drivePositionMeters;
  private double driveSpeedMetersPerSecond;
  private boolean feedbackAvailable;
  private SwerveModuleState desiredState = new SwerveModuleState();

  public MAXSwerveModule(ModuleConfig config) {
    name = config.name();
    driveSpark = createSpark(config.driveCanId(), config.driveSpark());
    steerSpark = createSpark(config.steerCanId(), config.steerSpark());
    double offsetDegrees = config.chassisOffsetDegrees();
    chassisOffset = Double.isFinite(offsetDegrees)
        ? Rotation2d.fromDegrees(offsetDegrees) : Rotation2d.kZero;

    // Safe resets preserve the encoder zero stored by REV Hardware Client.
    REVLibError driveResult = driveSpark.configure(Configs.driveConfig(config),
        ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    REVLibError steerResult = steerSpark.configure(Configs.steeringConfig(config),
        ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    configurationError = driveResult == REVLibError.kOk && steerResult == REVLibError.kOk
        ? ""
        : "%s SPARK setup failed (drive %d: %s, steer %d: %s)".formatted(
            name, config.driveCanId(), driveResult, config.steerCanId(), steerResult);

    driveEncoder = driveSpark.getEncoder();
    steerEncoder = steerSpark.getAbsoluteEncoder();
    driveController = driveSpark.getClosedLoopController();
    steerController = steerSpark.getClosedLoopController();
  }

  private static SparkBase createSpark(int canId, SparkModel model) {
    return switch (model) {
      case MAX -> new SparkMax(canId, MotorType.kBrushless);
      case FLEX -> new SparkFlex(canId, MotorType.kBrushless);
    };
  }

  public String getConfigurationError() {
    return configurationError;
  }

  public boolean readFeedback() {
    double angle = steerEncoder.getPosition();
    boolean angleOk = steerSpark.getLastError() == REVLibError.kOk
        && Double.isFinite(angle);
    double position = driveEncoder.getPosition();
    boolean positionOk = driveSpark.getLastError() == REVLibError.kOk
        && Double.isFinite(position);
    double speed = driveEncoder.getVelocity();
    boolean speedOk = driveSpark.getLastError() == REVLibError.kOk
        && Double.isFinite(speed);
    feedbackAvailable = angleOk && positionOk && speedOk;
    if (feedbackAvailable) {
      absoluteAngleRadians = angle;
      drivePositionMeters = position;
      driveSpeedMetersPerSecond = speed;
    }
    return feedbackAvailable;
  }

  public SwerveModuleState getState() {
    return new SwerveModuleState(driveSpeedMetersPerSecond, getChassisAngle());
  }

  public SwerveModulePosition getPosition() {
    return new SwerveModulePosition(drivePositionMeters, getChassisAngle());
  }

  private Rotation2d getChassisAngle() {
    return Rotation2d.fromRadians(absoluteAngleRadians).minus(chassisOffset);
  }

  public void setDesiredState(SwerveModuleState state) {
    desiredState = new SwerveModuleState(state.speedMetersPerSecond, state.angle);
    desiredState.optimize(getChassisAngle());

    Rotation2d encoderAngle = desiredState.angle.plus(chassisOffset);
    double angleSetpoint = MathUtil.inputModulus(encoderAngle.getRadians(), 0, 2 * Math.PI);
    driveController.setSetpoint(desiredState.speedMetersPerSecond, ControlType.kVelocity);
    steerController.setSetpoint(angleSetpoint, ControlType.kPosition);
  }

  public void stop() {
    driveSpark.stopMotor();
    steerSpark.stopMotor();
    desiredState = new SwerveModuleState(0.0, getChassisAngle());
  }

  public void publishTelemetry() {
    String key = "Swerve/" + name + "/";
    SwerveModuleState state = getState();
    SmartDashboard.putBoolean(key + "FeedbackAvailable", feedbackAvailable);
    SmartDashboard.putNumber(key + "AbsoluteDegrees", Math.toDegrees(absoluteAngleRadians));
    SmartDashboard.putNumber(key + "ChassisDegrees", state.angle.getDegrees());
    SmartDashboard.putNumber(key + "SpeedMps", state.speedMetersPerSecond);
    SmartDashboard.putNumber(key + "DistanceMeters", drivePositionMeters);
    SmartDashboard.putNumber(key + "TargetDegrees", desiredState.angle.getDegrees());
    SmartDashboard.putNumber(key + "TargetSpeedMps", desiredState.speedMetersPerSecond);
  }
}
