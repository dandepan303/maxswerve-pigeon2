package frc.robot;

import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.config.AbsoluteEncoderConfig;
import com.revrobotics.spark.config.SparkBaseConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import com.revrobotics.spark.config.SparkMaxConfig;
import frc.robot.Constants.ModuleConfig;
import frc.robot.Constants.ModuleConstants;
import frc.robot.Constants.SparkModel;
import frc.robot.Constants.ThroughBore;

public final class Configs {
  private Configs() {}

  private static SparkBaseConfig createSparkConfig(SparkModel model) {
    return switch (model) {
      case MAX -> new SparkMaxConfig();
      case FLEX -> new SparkFlexConfig();
    };
  }

  public static SparkBaseConfig driveConfig(ModuleConfig module) {
    SparkBaseConfig config = createSparkConfig(module.driveSpark());
    double metersPerMotorRotation = Math.PI * ModuleConstants.kWheelDiameterMeters
        / ModuleConstants.kDrivingMotorReduction;
    double freeWheelSpeedMetersPerSecond =
        module.driveMotor().freeSpeedRpm * metersPerMotorRotation / 60.0;

    config.inverted(module.driveInverted()).idleMode(IdleMode.kBrake).smartCurrentLimit(50);
    config.encoder.positionConversionFactor(metersPerMotorRotation)
        .velocityConversionFactor(metersPerMotorRotation / 60.0);
    config.closedLoop.feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(0.04, 0, 0)
        .outputRange(-0.30, 0.30)
        .feedForward.kV(12.0 / freeWheelSpeedMetersPerSecond);
    return config;
  }

  public static SparkBaseConfig steeringConfig(ModuleConfig module) {
    SparkBaseConfig config = createSparkConfig(module.steerSpark());
    double radiansPerRotation = 2.0 * Math.PI;
    config.idleMode(IdleMode.kBrake).smartCurrentLimit(20);
    config.absoluteEncoder
        .apply(module.steeringEncoder() == ThroughBore.V1
            ? AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoder
            : AbsoluteEncoderConfig.Presets.REV_ThroughBoreEncoderV2)
        .inverted(true)
        .positionConversionFactor(radiansPerRotation)
        .velocityConversionFactor(radiansPerRotation / 60.0);
    config.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
        .pid(1, 0, 0)
        .outputRange(-0.30, 0.30)
        .positionWrappingEnabled(true)
        .positionWrappingInputRange(0, radiansPerRotation);
    return config;
  }
}
