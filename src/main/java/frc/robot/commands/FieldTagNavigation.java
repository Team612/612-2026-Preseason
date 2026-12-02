package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.VisionConstants;
import frc.robot.navigation.TagNavigation;
import frc.robot.navigation.FieldDrive;
import edu.wpi.first.math.geometry.Pose3d;
import java.util.Optional;
import java.util.function.IntFunction;
import java.util.function.DoubleSupplier;
import java.util.function.BooleanSupplier;
import frc.robot.subsystems.Vision;

/** Targets need not be visible */
public class FieldTagNavigation extends Command {
  private final FieldDrive swerve;
  private final IntFunction<Optional<Pose3d>> tagLookup;
  private final DoubleSupplier clock;
  private final BooleanSupplier enabled;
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

  public FieldTagNavigation(FieldDrive swerve, Vision vision, int tagId,
      boolean rotateOnly, double distance, double left) {
    this(swerve, (tagIdValue) -> {
      return vision.getTagPose(tagIdValue);
    }, tagId, rotateOnly, distance, left,
        () -> {
          return Timer.getFPGATimestamp();
        }, () -> {
          return DriverStation.isEnabled();
        });
  }

  FieldTagNavigation(FieldDrive swerve, IntFunction<Optional<Pose3d>> tagLookup, int tagId,
      boolean rotateOnly, double distance, double left, DoubleSupplier clock,
      BooleanSupplier enabled) {
    this.swerve = swerve;
    this.tagLookup = tagLookup;
    this.clock = clock;
    this.enabled = enabled;
    this.tagId = tagId;
    this.rotateOnly = rotateOnly;
    this.distance = distance;
    this.left = left;
    addRequirements(swerve);
  }

  @Override
  public void initialize() {
    started = clock.getAsDouble();
    settledSince = Double.NaN;
    failed = false;
    complete = false;
    Optional<Pose3d> tagPose = tagLookup.apply(tagId);
    tag = null;
    if (tagPose.isPresent()) {
      tag = tagPose.get().toPose2d();
    }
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
    if (failed) {
      return;
    }
    if (!enabled.getAsBoolean() || !swerve.isReady()) {
      fail("Drivetrain unavailable");
      return;
    }
    double now = clock.getAsDouble();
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
    if (rotateOnly) {
      goal = new Pose2d(pose.getTranslation(), TagNavigation.facingHeading(pose, tag));
    }
    swerve.setNavigationGoal(goal);
    double positionError = pose.getTranslation().getDistance(goal.getTranslation());
    double angleError = Math.abs(MathUtil.angleModulus(goal.getRotation().minus(pose.getRotation()).getRadians()));
    boolean atGoal = (rotateOnly || positionError < VisionConstants.POSITION_TOLERANCE)
        && angleError < VisionConstants.ANGLE_TOLERANCE;
    boolean withinSettleBand =
        (rotateOnly || positionError < VisionConstants.POSITION_TOLERANCE
            + VisionConstants.POSITION_SETTLE_MARGIN)
        && angleError < VisionConstants.ANGLE_TOLERANCE
            + VisionConstants.ANGLE_SETTLE_MARGIN;
    boolean settling = !Double.isNaN(settledSince);
    if (atGoal || (settling && withinSettleBand)) {
      swerve.stop();
      if (Double.isNaN(settledSince)) {
        settledSince = now;
      }
      // Finish only inside the original tolerances
      complete = atGoal && now - settledSince >= VisionConstants.SETTLE_TIME_SECONDS;
    } else {
      settledSince = Double.NaN;
      if (!swerve.drive(TagNavigation.speeds(pose, goal, rotateOnly))) {
        fail("Drive rejected output");
        return;
      }
    }
    String status;
    if (complete) {
      status = "Complete";
    } else if (!Double.isNaN(settledSince)) {
      status = "Settling tag " + tagId;
    } else {
      status = "Tracking tag " + tagId;
    }
    SmartDashboard.putNumber("Navigation/TargetTagId", tagId);
    SmartDashboard.putString("Navigation/Status", status);
    SmartDashboard.putNumber("Navigation/PositionErrorMeters", positionError);
    SmartDashboard.putNumber("Navigation/AngleErrorDegrees", Math.toDegrees(angleError));
  }

  public boolean succeeded() {
    return complete && !failed;
  }
  @Override
  public boolean isFinished() {
    return failed || complete;
  }
  @Override public void end(boolean interrupted) {
    swerve.stop();
    if (interrupted) {
      SmartDashboard.putString("Navigation/Status", "Canceled");
    }
  }
}
