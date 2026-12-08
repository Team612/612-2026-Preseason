package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.VisionConstants;
import frc.robot.navigation.FieldDrive;
import frc.robot.navigation.TagNavigation;
import frc.robot.subsystems.Vision;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntFunction;
import java.util.function.IntSupplier;

public class FieldTagNavigation extends Command {
  private final FieldDrive swerve;
  private final IntFunction<Optional<Pose3d>> tagLookup;
  private final IntSupplier seenTagSupplier;
  private final DoubleSupplier seenDistanceSupplier;
  private final DoubleSupplier clock;
  private final BooleanSupplier enabled;
  private final int requestedTagId;
  private final boolean rotateOnly;
  private final double distance;
  private final double left;
  private int activeTagId;
  private Pose2d tag;
  private Pose2d goal;
  private double started;
  private double settledSince;
  private boolean failed;
  private boolean complete;

  public FieldTagNavigation(FieldDrive swerve, Vision vision, int tagId,
      boolean rotateOnly, double distance, double left) {
    this(
        swerve,
        tagIdValue -> vision.getTagPose(tagIdValue),
        vision::getFreshSeenTagId,
        vision::getLastSeenTagDistanceMeters,
        tagId,
        rotateOnly,
        distance,
        left,
        Timer::getFPGATimestamp,
        DriverStation::isEnabled);
  }

  FieldTagNavigation(
      FieldDrive swerve,
      IntFunction<Optional<Pose3d>> tagLookup,
      IntSupplier seenTagSupplier,
      DoubleSupplier seenDistanceSupplier,
      int tagId,
      boolean rotateOnly,
      double distance,
      double left,
      DoubleSupplier clock,
      BooleanSupplier enabled) {
    this.swerve = swerve;
    this.tagLookup = tagLookup;
    this.seenTagSupplier = seenTagSupplier;
    this.seenDistanceSupplier = seenDistanceSupplier;
    this.clock = clock;
    this.enabled = enabled;
    this.requestedTagId = tagId;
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
    activeTagId = requestedTagId;
    tag = null;
    goal = null;

    if (!Double.isFinite(distance) || distance <= 0 || !Double.isFinite(left)) {
      fail("Invalid tag or offset");
      return;
    }

    if (activeTagId == -1) {
      activeTagId = seenTagSupplier.getAsInt();
    }

    if (activeTagId >= 0) {
      Optional<Pose3d> tagPose = tagLookup.apply(activeTagId);
      if (tagPose.isPresent()) {
        tag = tagPose.get().toPose2d();
        goal = TagNavigation.alignmentPose(tag, distance, left);
      }
    }

    if (requestedTagId >= 0 && tag == null) {
      fail("Invalid tag or offset");
      return;
    }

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

    if (requestedTagId == -1 && tag == null) {
      int latestSeen = seenTagSupplier.getAsInt();
      if (latestSeen >= 0) {
        Optional<Pose3d> seenPose = tagLookup.apply(latestSeen);
        if (seenPose.isPresent()) {
          activeTagId = latestSeen;
          tag = seenPose.get().toPose2d();
        }
      }
    }

    if (tag == null) {
      settledSince = Double.NaN;
      swerve.stop();
      SmartDashboard.putString("Navigation/Status", "Waiting for seen tag");
      return;
    }

    Pose2d pose = swerve.getPose();
    if (rotateOnly) {
      goal = new Pose2d(pose.getTranslation(), TagNavigation.facingHeading(pose, tag));
    } else {
      goal = TagNavigation.alignmentPose(tag, distance, left);
    }
    swerve.setNavigationGoal(goal);

    double seenDist = seenDistanceSupplier.getAsDouble();
    if (Double.isFinite(seenDist)) {
      SmartDashboard.putNumber("Navigation/SeenTagDistanceMeters", seenDist);
    }

    double positionError = pose.getTranslation().getDistance(goal.getTranslation());
    double angleError = Math.abs(
        MathUtil.angleModulus(goal.getRotation().minus(pose.getRotation()).getRadians()));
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
      status = "Settling tag " + activeTagId;
    } else {
      status = "Tracking tag " + activeTagId;
    }
    SmartDashboard.putNumber("Navigation/TargetTagId", activeTagId);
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

  @Override
  public void end(boolean interrupted) {
    swerve.stop();
    if (interrupted) {
      SmartDashboard.putString("Navigation/Status", "Canceled");
    }
  }
}
