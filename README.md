# MAXSwerve with Pigeon 2.0

This Java project starts from REV's 2026 MAXSwerve template. It supports four 3-inch modules, SPARK MAX or SPARK Flex per motor, REV Through Bore steering encoders, and a CTRE Pigeon 2.0 for heading. It starts in robot-relative mode with a 0.5 m/s speed limit and a 0.75 rad/s turn limit. Autonomous starts idle. [REV template](https://github.com/REVrobotics/MAXSwerve-Java-Template)

## Set up the robot laptop

1. Install 2026 WPILib, Windows FRC Game Tools, REV Hardware Client 2, and CTRE Phoenix Tuner X. Open the cloned folder in WPILib VS Code. The project includes REVLib 2026.0.0 and Phoenix 6 26.3.1. Use a 2026 roboRIO image and compatible 2026 REV and CTRE firmware. REV's template uses SPARK MAX firmware 26.1.0. [WPILib installation](https://docs.wpilib.org/en/stable/docs/zero-to-robot/step-2/wpilib-setup.html) · [FRC Game Tools](https://docs.wpilib.org/en/stable/docs/getting-started/getting-started-frc-control-system/frc-game-tools.html) · [REV Hardware Client 2](https://docs.revrobotics.com/rev-hardware-client-2) · [CTRE Phoenix installation](https://v6.docs.ctr-electronics.com/en/stable/docs/installation/installation-frc.html)
2. Confirm the team number on the roboRIO, in Driver Station, and in the project. The project uses 2710 from the drivetrain labels. Use **WPILib: Set Team Number** if needed. [WPILib commands](https://docs.wpilib.org/en/stable/docs/software/wpilib-overview/wpilib-commands-vscode.html)
3. Mark the front of the robot. With the robot disabled, map SPARK CAN IDs to **front left, front right, rear left, rear right**. Trace the motor cables to verify drive vs. steer. The Through Bore Encoder goes to the steering SPARK. Use Phoenix Tuner X to find the Pigeon CAN ID and run its mount calibration if needed. [REV wiring](https://docs.revrobotics.com/ion-build/motion/maxswerve/wiring-maxswerve) · [Pigeon 2.0 mount calibration](https://v6.docs.ctr-electronics.com/en/stable/docs/hardware-reference/pigeon2/index.html)

## Fill in Constants.java

Edit [Constants.java](src/main/java/frc/robot/Constants.java). The four module entries share this order of fields.

```text
name, driveCanId, driveSpark, driveMotor,
steerCanId, steerSpark, steeringEncoder, chassisOffsetDegrees, driveInverted
```

- Replace all eight SPARK IDs. Use `MAX` for a SPARK MAX and `FLEX` for a SPARK Flex. A Vortex with a Solo Adapter wired to a SPARK MAX uses `MAX`. A Vortex docked to a SPARK Flex uses `FLEX`. Verify the defaults for each corner. Select `NEO` for a standard NEO or `NEO_VORTEX` for a Vortex. Choose `V1` or `V2` for the corresponding Through Bore Encoder. [Vortex controller options](https://docs.revrobotics.com/brushless/neo/vortex)
- Enter wheelbase and track width in inches, measured between steering axes. Enter the installed drive pinion tooth count. The code starts with a 22-tooth drive spur gear, 45-tooth wheel bevel gear, 15-tooth bevel pinion, and 3-inch wheel diameter. Verify the stock gearing and wheel size on your chassis. [REV gear options](https://www.revrobotics.com/maxswerve-spare-parts/)
- Enter `kPigeonCanId` and use `"rio"` for the roboRIO's built-in CAN bus or the name of your CANivore if the Pigeon is on that bus. The gyro is optional for the robot-relative bench test. [Phoenix CAN bus API](https://api.ctr-electronics.com/phoenix6/stable/java/com/ctre/phoenix6/CANBus.html)
- Leave the chassis offsets as `Double.NaN` for the first deploy. This allows calibration readings to appear with drivetrain motion inhibited. `Swerve/Status` reports the first missing or failed setup item.

## Calibrate and test

1. Build with **WPILib: Build Robot Code** while online, then use **WPILib: Deploy Robot Code** while the robot is disabled. [WPILib build and deploy](https://docs.wpilib.org/en/stable/docs/software/vscode-overview/deploying-robot-code.html)
2. With the robot disabled, use the MAXSwerve alignment tool and **Utilities → Absolute Encoder → Set Zero Offset** in REV Hardware Client 2 on each steering SPARK. Remove the tool. Restart robot code if needed and confirm each reading changes when you swivel that module by hand. [REV MAXSwerve calibration](https://docs.revrobotics.com/rev-hardware-client-2/guides/swerve-calibration)
3. Still disabled, point each wheel straight forward. In Elastic or another dashboard, read `Swerve/<corner>/AbsoluteDegrees` for that corner and enter it in the corresponding `chassisOffsetDegrees` field. This is the angle before the chassis offset, using the encoder direction configured by the code. Use the same forward-facing half-turn for each module based on its positive rolling direction. Confirm `FeedbackAvailable` on all corners before using the readings. Build and deploy again. With each wheel pointed forward, `ChassisDegrees` should be near zero modulo 360°.
4. With a mentor at Driver Station Disable, support the chassis on a stable stand with all four wheels clear. Keep hands clear of the wheels and gears. Confirm `Swerve/DriveReady`, put the Xbox controller in slot 0, and use **Teleoperated**. Test forward, left strafe, and rotation one at a time. If a wheel's direction is wrong, disable and compare its `TargetDegrees`, `ChassisDegrees`, and signed wheel speed. A wheel can turn 180° and reverse drive speed to produce the same motion. For a wheel that is aligned but rolls backward relative to its commanded state, check `driveInverted` for that corner. [WPILib swerve optimization](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-kinematics.html#module-angle-optimization)
5. While disabled, rotate the chassis counterclockwise and verify `Swerve/PigeonYawDeg` increases. `Swerve/GyroReady` should be true. Then test field-relative driving at low speed in a clear area. The code suspends field-relative motion if yaw becomes unavailable. [WPILib coordinate system](https://docs.wpilib.org/en/stable/docs/software/basic-programming/coordinate-system.html)

## Xbox controls

- **Left stick** moves forward, back, and sideways. **Right stick X** turns the chassis.
- **Back / View** toggles robot-relative and field-relative driving when the gyro is ready. It also switches back to robot-relative if the gyro has lost communication.
- **Start / Menu** sets the driver's field-relative forward direction to the robot's current heading. The odometry field origin stays in place.
- **Right bumper** holds the wheels in an X pattern.

## Code and telemetry

[RobotContainer.java](src/main/java/frc/robot/RobotContainer.java) binds the gamepad and calls `drive(...)` with normalized stick inputs. [DriveSubsystem.java](src/main/java/frc/robot/subsystems/DriveSubsystem.java) converts them to chassis speeds and four wheel states in front-left, front-right, rear-left, rear-right order. Each [MAXSwerveModule.java](src/main/java/frc/robot/subsystems/MAXSwerveModule.java) applies its chassis offset and sends a velocity and steering position to its SPARKs. [Configs.java](src/main/java/frc/robot/Configs.java) holds the conversion factors, starting gains, and initial 30% closed-loop output caps.

Use the `Swerve/` dashboard keys for setup status, measured and target wheel states, Pigeon yaw, and the odometry pose. The pose uses wheel distances, azimuths, and gyro heading. `OdometryReady` indicates that those inputs are available. After a feedback interruption, the code resumes from the last pose using a fresh sensor baseline. [WPILib swerve odometry](https://docs.wpilib.org/en/stable/docs/software/kinematics-and-odometry/swerve-drive-odometry.html)
