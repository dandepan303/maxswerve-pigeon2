// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.OIConstants;
import frc.robot.subsystems.DriveSubsystem;

public class RobotContainer {
  private final DriveSubsystem drive = new DriveSubsystem();
  private final CommandXboxController driver = new CommandXboxController(OIConstants.kDriverControllerPort);
  private boolean fieldRelative = false;

  public RobotContainer() {
    SmartDashboard.putBoolean("Swerve/FieldRelative", fieldRelative);
    configureButtonBindings();
    drive.setDefaultCommand(Commands.runEnd(this::driveFromJoystick, drive::stop, drive));
  }

  private void driveFromJoystick() {
    if (!DriverStation.isTeleopEnabled() || !driver.isConnected()) {
      drive.stop();
      return;
    }
    drive.drive(
        -MathUtil.applyDeadband(driver.getLeftY(), OIConstants.kDriveDeadband),
        -MathUtil.applyDeadband(driver.getLeftX(), OIConstants.kDriveDeadband),
        -MathUtil.applyDeadband(driver.getRightX(), OIConstants.kDriveDeadband),
        fieldRelative);
  }

  private void configureButtonBindings() {
    driver.back().and(DriverStation::isTeleopEnabled)
        .onTrue(Commands.runOnce(() -> {
          fieldRelative = !fieldRelative && drive.isGyroReady();
          SmartDashboard.putBoolean("Swerve/FieldRelative", fieldRelative);
        }));
    driver.start().and(DriverStation::isTeleopEnabled)
        .onTrue(Commands.runOnce(drive::zeroHeading));
    driver.rightBumper().and(DriverStation::isTeleopEnabled).and(driver::isConnected)
        .whileTrue(Commands.runEnd(drive::setX, drive::stop, drive));
  }

  public Command getAutonomousCommand() {
    return null;
  }
}
