package frc.robot.subsystems;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.VisionConstants;
import frc.robot.navigation.TagNavigation;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonCamera;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class Vision extends SubsystemBase {

  @FunctionalInterface
  public interface VisionMeasurementConsumer {
    void accept(Pose2d visionRobotPoseMeters, double timestampSeconds, Matrix<N3, N1> stdDevs);
  }

  private final AprilTagFieldLayout fieldLayout;
  private final PhotonCamera frontCamera;
  private final PhotonCamera backCamera;
  private final PhotonPoseEstimator frontPoseEstimator;
  private final PhotonPoseEstimator backPoseEstimator;
  private final VisionMeasurementConsumer measurementConsumer;

  private double frontTimestamp = -1.0;
  private double backTimestamp = -1.0;

  private PhotonPipelineResult frontLatestResult = new PhotonPipelineResult();
  private PhotonPipelineResult backLatestResult = new PhotonPipelineResult();
  private Pose2d latestEstimatedPose = new Pose2d();

  private int lastSeenTagId = -1;
  private Pose2d lastSeenTagFieldPose = null;
  private double lastSeenTagDistanceMeters = Double.NaN;
  private double lastSeenTagTimestampSeconds = Double.NEGATIVE_INFINITY;
  private final List<Pose2d> activeDetectedTagPoses = new ArrayList<>();
  private final List<Integer> activeDetectedTagIds = new ArrayList<>();

  public Vision(VisionMeasurementConsumer measurementConsumer) {
    this.measurementConsumer = measurementConsumer != null
        ? measurementConsumer
        : (pose, ts, std) -> {};

    AprilTagFieldLayout loadedLayout;
    boolean layoutLoaded = true;
    try {
      loadedLayout = AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeWelded);
    } catch (Exception ex) {
      layoutLoaded = false;
      DriverStation.reportError("Failed to load AprilTagFieldLayout: " + ex.getMessage(), false);
      loadedLayout = new AprilTagFieldLayout(List.of(), 16.54, 8.21);
    }
    this.fieldLayout = loadedLayout;

    this.frontCamera = new PhotonCamera(VisionConstants.kFrontCameraName);
    this.backCamera = new PhotonCamera(VisionConstants.kBackCameraName);

    this.frontPoseEstimator =
        new PhotonPoseEstimator(fieldLayout, VisionConstants.kRobotToFrontCam);
    this.backPoseEstimator =
        new PhotonPoseEstimator(fieldLayout, VisionConstants.kRobotToBackCam);

    // Tunable weights on Elastic / SmartDashboard:
    // Higher TagTrustWeight -> estimator relies MORE on AprilTags; higher OdometryTrustWeight -> relies more on swerve odometry
    SmartDashboard.putNumber("Vision/TagTrustWeight", VisionConstants.kDefaultTagTrustWeight);
    SmartDashboard.putNumber("Vision/OdometryTrustWeight", VisionConstants.kDefaultOdometryTrustWeight);
    SmartDashboard.putNumber("Vision/StdDevScale", 1.0);
    SmartDashboard.putBoolean("Vision/FieldLayoutLoaded", layoutLoaded);
    SmartDashboard.putNumber("Vision/LayoutTagCount", fieldLayout.getTags().size());
  }

  @Override
  public void periodic() {
    activeDetectedTagPoses.clear();
    activeDetectedTagIds.clear();

    List<PhotonPipelineResult> frontUnread = frontCamera.getAllUnreadResults();
    if (!frontUnread.isEmpty()) {
      frontLatestResult = frontUnread.get(frontUnread.size() - 1);
      frontTimestamp = processCameraResults(frontUnread, frontPoseEstimator, frontTimestamp);
    }

    List<PhotonPipelineResult> backUnread = backCamera.getAllUnreadResults();
    if (!backUnread.isEmpty()) {
      backLatestResult = backUnread.get(backUnread.size() - 1);
      backTimestamp = processCameraResults(backUnread, backPoseEstimator, backTimestamp);
    }

    recordSeenTags(frontLatestResult);
    recordSeenTags(backLatestResult);

    SmartDashboard.putBoolean("Vision/FrontConnected", frontCamera.isConnected());
    SmartDashboard.putBoolean("Vision/BackConnected", backCamera.isConnected());
    SmartDashboard.putBoolean("Vision/FrontHasTarget", frontHasTarget());
    SmartDashboard.putBoolean("Vision/BackHasTarget", backHasTarget());
    SmartDashboard.putNumber("Vision/FrontBestTagId", getFrontBestTagId());
    SmartDashboard.putNumber("Vision/BackBestTagId", getBackBestTagId());
    SmartDashboard.putNumber("Vision/LastSeenTagId", lastSeenTagId);
    SmartDashboard.putNumber("Vision/LastSeenTagDistanceMeters", lastSeenTagDistanceMeters);
    SmartDashboard.putString("Vision/ActiveTagIds", activeDetectedTagIds.toString());

    if (lastSeenTagFieldPose != null) {
      SmartDashboard.putNumber("Vision/LastSeenTagFieldXMeters", lastSeenTagFieldPose.getX());
      SmartDashboard.putNumber("Vision/LastSeenTagFieldYMeters", lastSeenTagFieldPose.getY());
      SmartDashboard.putNumber("Vision/LastSeenTagFieldHeadingDeg", lastSeenTagFieldPose.getRotation().getDegrees());
    }

    double[] tagCoords = new double[activeDetectedTagPoses.size() * 3];
    for (int i = 0; i < activeDetectedTagPoses.size(); i++) {
      Pose2d p = activeDetectedTagPoses.get(i);
      tagCoords[i * 3] = p.getX();
      tagCoords[i * 3 + 1] = p.getY();
      tagCoords[i * 3 + 2] = p.getRotation().getDegrees();
    }
    SmartDashboard.putNumberArray("Vision/DetectedTagPoses", tagCoords);
  }

  private void recordSeenTags(PhotonPipelineResult result) {
    if (result == null || !result.hasTargets()) {
      return;
    }
    double now = Timer.getFPGATimestamp();
    double ts = result.getTimestampSeconds();
    double frameAge = now - ts;
    // Allow small coprocessor clock lead (-0.05s) so NT4 clock jitter does not drop frames
    if (!Double.isFinite(ts) || !Double.isFinite(frameAge)
        || frameAge < -0.05 || frameAge > VisionConstants.MAX_FRAME_AGE) {
      return;
    }

    for (PhotonTrackedTarget target : result.getTargets()) {
      int fiducialId = target.getFiducialId();
      if (fiducialId < 0) {
        continue;
      }
      Optional<Pose3d> layoutTagPose = fieldLayout.getTagPose(fiducialId);
      if (layoutTagPose.isEmpty()) {
        continue;
      }
      Pose2d tagFieldPose2d = layoutTagPose.get().toPose2d();
      activeDetectedTagPoses.add(tagFieldPose2d);
      if (!activeDetectedTagIds.contains(fiducialId)) {
        activeDetectedTagIds.add(fiducialId);
      }

      Transform3d camToTarget = target.getBestCameraToTarget();
      double distanceMeters = Double.NaN;
      if (camToTarget != null) {
        double norm = camToTarget.getTranslation().getNorm();
        if (Double.isFinite(norm) && norm >= 0.0) {
          distanceMeters = norm;
        }
      }

      if (ts < lastSeenTagTimestampSeconds) {
        continue;
      }
      lastSeenTagId = fiducialId;
      lastSeenTagFieldPose = tagFieldPose2d;
      lastSeenTagDistanceMeters = distanceMeters;
      lastSeenTagTimestampSeconds = Math.min(ts, now);
    }
  }

  private double processCameraResults(
      List<PhotonPipelineResult> results, PhotonPoseEstimator estimator, double lastTimestamp) {
    double now = Timer.getFPGATimestamp();
    for (PhotonPipelineResult result : results) {
      double timestamp = result.getTimestampSeconds();
      double age = now - timestamp;
      // Allow slight clock lead (-0.05s) and clamp timestamp to `now` so pose estimator never rejects it
      if (!Double.isFinite(timestamp) || timestamp <= lastTimestamp
          || age < -0.05 || age > VisionConstants.MAX_FRAME_AGE) {
        continue;
      }
      lastTimestamp = timestamp;
      if (!result.hasTargets()) {
        continue;
      }

      Optional<EstimatedRobotPose> visionEst = estimator.estimateCoprocMultiTagPose(result);
      if (visionEst.isEmpty()) {
        visionEst = estimator.estimateLowestAmbiguityPose(result);
      }

      if (visionEst.isPresent()) {
        EstimatedRobotPose est = visionEst.get();
        Matrix<N3, N1> stdDevs = calculateStdDevs(est, est.targetsUsed);

        double confidenceScale = SmartDashboard.getNumber("Vision/StdDevScale", 1.0);
        if (!Double.isFinite(confidenceScale)) {
          confidenceScale = 1.0;
        }
        confidenceScale = MathUtil.clamp(confidenceScale, 0.1, 10.0);

        double tagTrustWeight = SmartDashboard.getNumber(
            "Vision/TagTrustWeight", VisionConstants.kDefaultTagTrustWeight);
        if (!Double.isFinite(tagTrustWeight)) {
          tagTrustWeight = VisionConstants.kDefaultTagTrustWeight;
        }
        tagTrustWeight = MathUtil.clamp(tagTrustWeight, 0.1, 10.0);

        // Higher TagTrustWeight -> smaller vision stdDevs -> heavier vision weight in Kalman filter
        double effectiveScale = confidenceScale / tagTrustWeight;

        if (stdDevs.get(0, 0) < Double.MAX_VALUE) {
          stdDevs = stdDevs.times(effectiveScale);
        }

        Pose3d pose = est.estimatedPose;
        if (Double.isFinite(pose.getX()) && Double.isFinite(pose.getY())
            && Double.isFinite(pose.getZ()) && Double.isFinite(pose.getRotation().getZ())
            && pose.getX() >= -0.5 && pose.getX() <= fieldLayout.getFieldLength() + 0.5
            && pose.getY() >= -0.5 && pose.getY() <= fieldLayout.getFieldWidth() + 0.5
            && Math.abs(pose.getZ()) <= VisionConstants.kMaxPoseHeightMeters
            && stdDevs.get(0, 0) < Double.MAX_VALUE) {
          Pose2d estPose2d = est.estimatedPose.toPose2d();
          latestEstimatedPose = estPose2d;
          double safeTimestamp = Math.min(est.timestampSeconds, now);
          measurementConsumer.accept(estPose2d, safeTimestamp, stdDevs);
        }
      }
    }
    return lastTimestamp;
  }

  private Matrix<N3, N1> calculateStdDevs(
      EstimatedRobotPose estimatedPose, List<PhotonTrackedTarget> targets) {
    int numTags = 0;
    double avgDist = 0.0;

    for (PhotonTrackedTarget tgt : targets) {
      Optional<Pose3d> tagPose = fieldLayout.getTagPose(tgt.getFiducialId());
      if (tagPose.isEmpty()) {
        continue;
      }
      numTags++;
      avgDist += tagPose.get().toPose2d().getTranslation()
          .getDistance(estimatedPose.estimatedPose.toPose2d().getTranslation());
    }

    if (numTags == 0) {
      return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
    }

    avgDist /= numTags;

    if (numTags == 1) {
      PhotonTrackedTarget bestTarget = targets.get(0);
      if (!Double.isFinite(bestTarget.getPoseAmbiguity())
          || bestTarget.getPoseAmbiguity() < 0
          || bestTarget.getPoseAmbiguity() > VisionConstants.kMaxSingleTagAmbiguity
          || avgDist > VisionConstants.MAX_TARGET_RANGE) {
        return VecBuilder.fill(Double.MAX_VALUE, Double.MAX_VALUE, Double.MAX_VALUE);
      }
    }

    Matrix<N3, N1> baseStdDevs = numTags > 1
        ? VisionConstants.kMultiTagStdDevs
        : VisionConstants.kSingleTagStdDevs;

    double scale = 1.0 + (avgDist * avgDist / 30.0);
    return baseStdDevs.times(scale);
  }

  public int getFreshSeenTagId() {
    double age = Timer.getFPGATimestamp() - lastSeenTagTimestampSeconds;
    if (!Double.isFinite(age) || age < -0.05 || age > VisionConstants.MAX_FRAME_AGE) {
      return -1;
    }
    return lastSeenTagId;
  }

  private boolean hasFreshTargets(PhotonPipelineResult result) {
    if (result == null) {
      return false;
    }
    double age = Timer.getFPGATimestamp() - result.getTimestampSeconds();
    return result.hasTargets() && Double.isFinite(age)
        && age >= -0.05 && age <= VisionConstants.MAX_FRAME_AGE;
  }

  public int getLastSeenTagId() {
    return lastSeenTagId;
  }

  public Optional<Pose2d> getLastSeenTagFieldPose() {
    if (lastSeenTagId < 0 || lastSeenTagFieldPose == null) {
      return Optional.empty();
    }
    return Optional.of(lastSeenTagFieldPose);
  }

  public double getLastSeenTagDistanceMeters() {
    return lastSeenTagDistanceMeters;
  }

  public Optional<Pose2d> getTargetFieldSpotForSeenTag(double distanceMeters, double leftMeters) {
    Optional<Pose2d> tagPose = getLastSeenTagFieldPose();
    if (tagPose.isEmpty() || !Double.isFinite(distanceMeters) || distanceMeters <= 0.0
        || !Double.isFinite(leftMeters)) {
      return Optional.empty();
    }
    return Optional.of(TagNavigation.alignmentPose(tagPose.get(), distanceMeters, leftMeters));
  }

  public List<Pose2d> getActiveDetectedTagPoses() {
    return List.copyOf(activeDetectedTagPoses);
  }

  public PhotonCamera getFrontCamera() {
    return frontCamera;
  }

  public PhotonCamera getBackCamera() {
    return backCamera;
  }

  public PhotonPipelineResult getFrontLatestResult() {
    return frontLatestResult;
  }

  public PhotonPipelineResult getBackLatestResult() {
    return backLatestResult;
  }

  public boolean frontHasTarget() {
    return hasFreshTargets(frontLatestResult);
  }

  public boolean backHasTarget() {
    return hasFreshTargets(backLatestResult);
  }

  public int getFrontBestTagId() {
    return frontHasTarget() ? frontLatestResult.getBestTarget().getFiducialId() : -1;
  }

  public int getBackBestTagId() {
    return backHasTarget() ? backLatestResult.getBestTarget().getFiducialId() : -1;
  }

  public Optional<PhotonTrackedTarget> getFrontTarget(int tagId) {
    if (!frontHasTarget()) {
      return Optional.empty();
    }
    if (tagId == -1) {
      return Optional.of(frontLatestResult.getBestTarget());
    }
    for (PhotonTrackedTarget target : frontLatestResult.getTargets()) {
      if (target.getFiducialId() == tagId) {
        return Optional.of(target);
      }
    }
    return Optional.empty();
  }

  public Optional<PhotonTrackedTarget> getBackTarget(int tagId) {
    if (!backHasTarget()) {
      return Optional.empty();
    }
    if (tagId == -1) {
      return Optional.of(backLatestResult.getBestTarget());
    }
    for (PhotonTrackedTarget target : backLatestResult.getTargets()) {
      if (target.getFiducialId() == tagId) {
        return Optional.of(target);
      }
    }
    return Optional.empty();
  }

  public Optional<Pose3d> getTagPose(int tagId) {
    return fieldLayout.getTagPose(tagId);
  }

  public Pose2d getLatestEstimatedPose() {
    return latestEstimatedPose;
  }

  public Transform3d getRobotToFrontCam() {
    return VisionConstants.kRobotToFrontCam;
  }

  public Transform3d getRobotToBackCam() {
    return VisionConstants.kRobotToBackCam;
  }
}
