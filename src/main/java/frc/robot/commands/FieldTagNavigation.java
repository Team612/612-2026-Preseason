package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.HolonomicDriveController;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.Trajectory;
import edu.wpi.first.math.trajectory.TrajectoryConfig;
import edu.wpi.first.math.trajectory.TrajectoryGenerator;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.VisionConstants;
import frc.robot.navigation.FieldDrive;
import frc.robot.navigation.TagNavigation;
import frc.robot.subsystems.Vision;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;
import java.util.function.IntFunction;
import java.util.function.IntSupplier;

/**
 * Field-pose-based AprilTag navigation supporting:
 * 1) Turning to face any layout tag WITHOUT seeing it (rotateOnly = true).
 * 2) Aligning to a fixed offset (e.g., 1.0m in front, 0.5m left) of any tag from ANY starting pose,
 *    even WITHOUT seeing that tag (uses smooth trajectory planning + HolonomicDriveController).
 */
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
  private final boolean useTrajectoryPath;

  private final HolonomicDriveController holonomicController;

  private int activeTagId;
  private Pose2d tag;
  private Pose2d goal;
  private Trajectory plannedTrajectory;
  private double trajectoryStartTime;
  private double started;
  private double settledSince;
  private boolean failed;
  private boolean complete;

  public FieldTagNavigation(FieldDrive swerve, Vision vision, int tagId,
      boolean rotateOnly, double distance, double left) {
    this(swerve, vision, tagId, rotateOnly, distance, left, !rotateOnly);
  }

  public FieldTagNavigation(FieldDrive swerve, Vision vision, int tagId,
      boolean rotateOnly, double distance, double left, boolean useTrajectoryPath) {
    this(
        swerve,
        vision::getTagPose,
        vision::getFreshSeenTagId,
        vision::getLastSeenTagDistanceMeters,
        tagId,
        rotateOnly,
        distance,
        left,
        useTrajectoryPath,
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
      boolean useTrajectoryPath,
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
    this.useTrajectoryPath = useTrajectoryPath;

    PIDController xController = new PIDController(VisionConstants.TRANSLATION_KP, 0.0, 0.0);
    PIDController yController = new PIDController(VisionConstants.TRANSLATION_KP, 0.0, 0.0);
    ProfiledPIDController thetaController = new ProfiledPIDController(
        VisionConstants.ROTATION_KP,
        0.0,
        0.0,
        new TrapezoidProfile.Constraints(
            VisionConstants.MAX_ANGULAR_SPEED,
            VisionConstants.MAX_ANGULAR_SPEED * 2.5));
    thetaController.enableContinuousInput(-Math.PI, Math.PI);
    this.holonomicController = new HolonomicDriveController(xController, yController, thetaController);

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
    plannedTrajectory = null;
    trajectoryStartTime = Double.NaN;
    swerve.setPlannedPath(List.of());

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
      fail("Tag " + requestedTagId + " not found in field layout");
      return;
    }

    swerve.stop();
  }

  private void buildTrajectoryIfNeeded(Pose2d startPose, Pose2d targetGoal, double now) {
    if (!useTrajectoryPath || rotateOnly || plannedTrajectory != null) {
      return;
    }
    double dist = startPose.getTranslation().getDistance(targetGoal.getTranslation());
    if (dist < 0.25) {
      return;
    }
    try {
      Translation2d delta = targetGoal.getTranslation().minus(startPose.getTranslation());
      Rotation2d travelHeading = delta.getAngle();
      // Approach along the vector pointing into the goal facing direction so the robot arrives cleanly
      Rotation2d endHeading = targetGoal.getRotation();

      Pose2d trajStart = new Pose2d(startPose.getTranslation(), travelHeading);
      Pose2d trajEnd = new Pose2d(targetGoal.getTranslation(), endHeading);

      // Add a smooth standoff staging waypoint 0.6m behind the goal along the approach line
      List<Translation2d> interiorWaypoints = new ArrayList<>();
      if (dist > 1.2) {
        Translation2d staging = targetGoal.getTranslation()
            .minus(new Translation2d(0.6, endHeading));
        interiorWaypoints.add(staging);
      }

      TrajectoryConfig config = new TrajectoryConfig(
          VisionConstants.MAX_LINEAR_SPEED,
          VisionConstants.MAX_LINEAR_SPEED * 1.5);
      plannedTrajectory = TrajectoryGenerator.generateTrajectory(
          trajStart, interiorWaypoints, trajEnd, config);
      trajectoryStartTime = now;

      List<Pose2d> preview = new ArrayList<>();
      for (Trajectory.State s : plannedTrajectory.getStates()) {
        preview.add(new Pose2d(s.poseMeters.getTranslation(), targetGoal.getRotation()));
      }
      swerve.setPlannedPath(preview);
    } catch (Exception ex) {
      plannedTrajectory = null;
    }
  }

  private void fail(String reason) {
    failed = true;
    swerve.stop();
    swerve.setPlannedPath(List.of());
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
      SmartDashboard.putString("Navigation/Status", "Waiting for initial tag localization");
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
      buildTrajectoryIfNeeded(pose, goal, now);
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
      ChassisSpeeds outputSpeeds;
      if (plannedTrajectory != null && !rotateOnly) {
        double elapsed = Math.max(0.0, now - trajectoryStartTime);
        Trajectory.State desiredState = plannedTrajectory.sample(
            Math.min(elapsed, plannedTrajectory.getTotalTimeSeconds()));
        outputSpeeds = holonomicController.calculate(pose, desiredState, goal.getRotation());
        // Clamp speeds to VisionConstants limits
        double linNorm = Math.hypot(outputSpeeds.vxMetersPerSecond, outputSpeeds.vyMetersPerSecond);
        if (linNorm > VisionConstants.MAX_LINEAR_SPEED) {
          double scale = VisionConstants.MAX_LINEAR_SPEED / linNorm;
          outputSpeeds.vxMetersPerSecond *= scale;
          outputSpeeds.vyMetersPerSecond *= scale;
        }
        outputSpeeds.omegaRadiansPerSecond = MathUtil.clamp(
            outputSpeeds.omegaRadiansPerSecond,
            -VisionConstants.MAX_ANGULAR_SPEED,
            VisionConstants.MAX_ANGULAR_SPEED);
      } else {
        outputSpeeds = TagNavigation.speeds(pose, goal, rotateOnly);
      }

      if (!swerve.drive(outputSpeeds)) {
        fail("Drive rejected output");
        return;
      }
    }

    String status;
    if (complete) {
      status = "Complete";
    } else if (!Double.isNaN(settledSince)) {
      status = "Settling tag " + activeTagId;
    } else if (rotateOnly) {
      status = "Facing tag " + activeTagId;
    } else {
      status = "Navigating to tag " + activeTagId;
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
    swerve.setPlannedPath(List.of());
    if (interrupted) {
      SmartDashboard.putString("Navigation/Status", "Canceled");
    }
  }
}
