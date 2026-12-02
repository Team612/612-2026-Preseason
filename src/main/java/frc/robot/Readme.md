# Readme

• Left Joystick: Controls Translation (Moving in the 2D plane: Up, Down, Left, Right / Strafing).
• Right Joystick: Controls Rotation (Spinning clockwise or counter-clockwise) 

Same in robot relative and field relative   

Default will begin in field relative, right bumper toggles to robot relative and so forth

Awaiting testing

TODO: 
encoder offsets tuning hasn't been saved unfortunately but tuning them should be easy and quick

testing the most recent implementation

ensure toggle right bumper works

hopefully later on create unit tests

start programming robot arm

In Elastic, add a Field widget bound to your Field2d topic such as SmartDashboard/Field or Pose, then enable the Static and Robot objects in the widget properties so Tag1 through Tag32 poses from AprilTagFieldLayout (k2026RebuiltWelded) and your robot pose render on the field, publishing detected tag poses and goal poses to Field2d objects in code if desired. For tag vs. odometry weighting, lower kSingleTagStdDevs and kMultiTagStdDevs in Constants.VisionConstants or adjust Vision/StdDevScale on SmartDashboard while keeping kOdometryStdDevs higher to favor AprilTag measurements without removing ambiguity and range checks. Blind turning to a tag and aligning to 1.0 m in front and 0.5 m left using field pose are already wired via FieldTagNavigation and TagNavigation.alignmentPose in RobotContainer, so verify positive left matches your robot's left side on the floor. Finally, for the PathPlanner reach goal on the mock Rebuilt field, configure PathPlanner's AutoBuilder in Swerve using your pose supplier, resetPose, robot-relative speeds/drive, PPHolonomicDriveController, RobotConfig, and alliance flipping, then call AutoBuilder.pathfindToPose(TagNavigation.alignmentPose(tagPose.toPose2d(), 1.0, 0.5), constraints, 0.0) between target tags