# Knightfall 6901 | Teleop swerve starter

1. In WPILib 2026 VS Code, create a new Java Timed Robot project for 6901 using package frc.robot. Keep Main.java. Replace src/main/java/frc/robot/Robot.java with the supplied file. Use a fresh project so you preserve your existing code.
2. In WPILib's vendor dependency manager install REVLib 2026 and CTRE Phoenix 6 for 2026. Build Robot Code. Check SPARK MAX and Pigeon firmware compatibility.
3. Verify four MAXSwerve modules with NEO drives, NEO 550 steering, two SPARK MAX controllers per corner and a REV Through Bore absolute encoder on each steering controller. Pigeon 2 must be on roboRIO CAN with correct mounting orientation. This code persists SPARK configurations on startup, including current limits and steering gains. Save existing settings and check every ID before deploying.
4. Replace PIGEON_ID and each pair of -1 values in MAP. FL, FR, RL, RR are from the robot's perspective facing forward. Use REV Hardware Client for SPARK IDs and Phoenix Tuner X for Pigeon ID. Enter measured steering pivot spacing in meters. Leave Double.NaN for all four forward readings initially.
5. Secure robot on stands, wheels clear. With power off, align each module to a known forward orientation. Power up and deploy while disabled. Read FL/AbsoluteTurns, FR/AbsoluteTurns, RL/AbsoluteTurns, RR/AbsoluteTurns on the SmartDashboard NetworkTables tab. Check ReadOK. Verify readings change with angle, increasing counterclockwise viewed from above. Power down before manually moving any module. A plausible reading alone cannot detect a frozen sensor. If changing encoder inversion or hardware zero, remeasure. Use the actual displayed forward values in turns [0,1), not degrees or an additional chassis offset.
6. Replace each Double.NaN with its measured reading. Build and redeploy. Keep everyone clear and a driver ready to disable. With wheels raised, briefly hold X in teleop. Disable immediately if any wheel hunts or spins continuously. Verify steering feedback and tune before driving. Next check forward, strafe and rotation at low input holding RB. If the rolling direction alone is wrong, correct driveReversed for that corner. Verify yaw sign and zero before field driving. Faults require fixing the cause and restarting robot code.
7. Xbox port 0. Left stick translates, right X rotates, LB slows, RB selects robot-relative while held, X holds the X stance, Y sets field forward while stationary. Default field heading follows Pigeon yaw until Y is pressed. With no input the motors stop. Teleop only. Open-loop drive limited to 15% duty, steering to 18%. These limits are starting values, not measured speeds. No odometry or path following.

Reference links
- https://github.com/REVrobotics/MAXSwerve-Java-Template
- https://docs.revrobotics.com/rev-hardware-client-2/guides/swerve-calibration
- https://docs.wpilib.org/en/stable/docs/software/vscode-overview/3rd-party-libraries.html

