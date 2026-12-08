package frc.robot.navigation;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants.VisionConstants;

public final class TagNavigation {

  private TagNavigation() {
  }

  /**
   * Computes the target field Pose2d located {@code distanceMeters} in front of the tag (along the
   * tag's outward normal) and {@code leftMeters} to the left of the tag's outward normal (from the
   * tag's perspective, or driver/robot perspective facing the tag: +Y in tag frame is tag's left,
   * while facing the tag means robot heading = tagHeading + 180 deg).
   *
   * <p>Note: In WPILib AprilTag coordinates, +X points OUT of the tag face into the field, +Z
   * points UP, and +Y points to the LEFT when looking out from the tag (which is to the RIGHT when
   * facing the tag). When standing in front of a tag and facing it, "to the left" from the
   * robot's perspective is -Y in tag frame (or +Y if defined in tag frame). Here we offset in the
   * tag's frame: +X = distanceMeters in front of tag, -Y = leftMeters from the approaching robot's
   * perspective (so +0.5m left moves 0.5m to the robot's left while facing the tag).
   */
  public static Pose2d alignmentPose(Pose2d tagPose, double distanceMeters, double leftMeters) {
    Transform2d offsetFromTag =
        new Transform2d(
            new Translation2d(distanceMeters, -leftMeters),
            Rotation2d.kPi);
    return tagPose.transformBy(offsetFromTag);
  }

  /**
   * Returns the field-relative heading the robot must adopt at {@code robotPose} so its front
   * points directly at {@code tagPose}.
   */
  public static Rotation2d facingHeading(Pose2d robotPose, Pose2d tagPose) {
    Translation2d toTag = tagPose.getTranslation().minus(robotPose.getTranslation());
    if (toTag.getNorm() < 1e-6) {
      return tagPose.getRotation().plus(Rotation2d.kPi);
    }
    return toTag.getAngle();
  }

  /**
   * Computes robot-relative {@link ChassisSpeeds} to drive from {@code currentPose} toward
   * {@code goalPose}.
   */
  public static ChassisSpeeds speeds(Pose2d currentPose, Pose2d goalPose, boolean rotateOnly) {
    double vxField = 0.0;
    double vyField = 0.0;

    if (!rotateOnly) {
      Translation2d error = goalPose.getTranslation().minus(currentPose.getTranslation());
      double dist = error.getNorm();
      if (dist > VisionConstants.POSITION_TOLERANCE) {
        double speed = MathUtil.clamp(
            dist * VisionConstants.TRANSLATION_KP,
            VisionConstants.MIN_LINEAR_SPEED,
            VisionConstants.MAX_LINEAR_SPEED);
        vxField = speed * (error.getX() / dist);
        vyField = speed * (error.getY() / dist);
      }
    }

    double angleError = MathUtil.angleModulus(
        goalPose.getRotation().minus(currentPose.getRotation()).getRadians());
    double omega = 0.0;
    if (Math.abs(angleError) > VisionConstants.ANGLE_TOLERANCE) {
      double mag = MathUtil.clamp(
          Math.abs(angleError) * VisionConstants.ROTATION_KP,
          VisionConstants.MIN_ANGULAR_SPEED,
          VisionConstants.MAX_ANGULAR_SPEED);
      omega = Math.copySign(mag, angleError);
    }

    return ChassisSpeeds.fromFieldRelativeSpeeds(
        vxField, vyField, omega, currentPose.getRotation());
  }
}
