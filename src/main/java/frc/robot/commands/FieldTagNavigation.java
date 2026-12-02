package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.VisionConstants;
import frc.robot.navigation.TagNavigation;
import frc.robot.subsystems.Swerve;
import frc.robot.subsystems.Vision;

// Targets field layout tags using da odometry target visibility is not needed amigo
public class FieldTagNavigation extends Command {
  private final Swerve swerve;
  private final Vision vision;
  private final int tagId;
  private final boolean rotateOnly;
  private final double distance;
  private final double left;
  private Pose2d tag;
  private Pose2d goal;
  private double started;
  private double settledSince;
  private boolean failed;
  private boolean complete;

  public FieldTagNavigation(Swerve swerve, Vision vision, int tagId,
      boolean rotateOnly, double distance, double left) {
    this.swerve = swerve;
    this.vision = vision;
    this.tagId = tagId;
    this.rotateOnly = rotateOnly;
    this.distance = distance;
    this.left = left;
    addRequirements(swerve);
  }

  @Override
  public void initialize() {
    started = Timer.getFPGATimestamp();
    settledSince = Double.NaN;
    failed = false;
    complete = false;
    tag = vision.getTagPose(tagId).map(p -> p.toPose2d()).orElse(null);
    if (tag == null || !Double.isFinite(distance) || distance <= 0 || !Double.isFinite(left)) {
      fail("Invalid tag or offset");
      return;
    }
    goal = TagNavigation.alignmentPose(tag, distance, left);
    swerve.stop();
  }

  private void fail(String reason) {
    failed = true;
    swerve.stop();
    SmartDashboard.putString("Navigation/Status", reason);
  }

  @Override
  public void execute() {
    if (failed) return;
    if (!DriverStation.isEnabled() || !swerve.isReady()) {
      fail("Drivetrain unavailable");
      return;
    }
    double now = Timer.getFPGATimestamp();
    if (now - started > VisionConstants.kNavigationTimeoutSeconds) {
      fail("Timed out");
      return;
    }
    if (!swerve.hasFieldPose()) {
      settledSince = Double.NaN;
      swerve.stop();
      SmartDashboard.putString("Navigation/Status", "Waiting for field localization");
      return;
    }
    Pose2d pose = swerve.getPose();
    if (rotateOnly) goal = new Pose2d(pose.getTranslation(), TagNavigation.facingHeading(pose, tag));
    swerve.getField().getObject("NavigationGoal").setPose(goal);
    double positionError = pose.getTranslation().getDistance(goal.getTranslation());
    double angleError = Math.abs(MathUtil.angleModulus(goal.getRotation().minus(pose.getRotation()).getRadians()));
    boolean atGoal = (rotateOnly || positionError < VisionConstants.POSITION_TOLERANCE)
        && angleError < VisionConstants.ANGLE_TOLERANCE;
    if (atGoal) {
      swerve.stop();
      if (Double.isNaN(settledSince)) settledSince = now;
      complete = now - settledSince >= 0.25;
    } else {
      settledSince = Double.NaN;
      if (!swerve.drive(TagNavigation.speeds(pose, goal, rotateOnly))) {
        fail("Drive rejected output");
        return;
      }
    }
    SmartDashboard.putString("Navigation/Status", complete ? "Complete" : "Tracking tag " + tagId);
    SmartDashboard.putNumber("Navigation/PositionErrorMeters", positionError);
    SmartDashboard.putNumber("Navigation/AngleErrorDegrees", Math.toDegrees(angleError));
  }

  public boolean succeeded() { return complete && !failed; }
  @Override public boolean isFinished() { return failed || complete; }
  @Override public void end(boolean interrupted) {
    swerve.stop();
    if (interrupted) SmartDashboard.putString("Navigation/Status", "Canceled");
  }
}
