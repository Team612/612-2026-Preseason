package frc.robot.navigation;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants.VisionConstants;

/** Blue origin coordinates */
public final class TagNavigation {
  private TagNavigation() {
  }

  /** Distance out of tag Left robot left facing tag */
  public static Pose2d alignmentPose(Pose2d tag, double distance, double left) {
    if (!Double.isFinite(distance) || distance <= 0 || !Double.isFinite(left)) {
      throw new IllegalArgumentException("Tag distance must be positive and offsets finite");
    }
    return tag.transformBy(new Transform2d(distance, -left, Rotation2d.kPi));
  }

  public static Rotation2d facingHeading(Pose2d robot, Pose2d tag) {
    Translation2d delta = tag.getTranslation().minus(robot.getTranslation());
    if (delta.getNorm() < 1e-6) {
      return robot.getRotation();
    }
    return delta.getAngle();
  }

  /** Use fused heading for field control */
  public static ChassisSpeeds speeds(Pose2d robot, Pose2d target, boolean rotateOnly) {
    Translation2d error = target.getTranslation().minus(robot.getTranslation());
    Translation2d velocity = error.times(VisionConstants.TRANSLATION_KP);
    if (velocity.getNorm() > VisionConstants.MAX_LINEAR_SPEED) {
      velocity = velocity.times(VisionConstants.MAX_LINEAR_SPEED / velocity.getNorm());
    }
    double angle = MathUtil.angleModulus(target.getRotation().minus(robot.getRotation()).getRadians());
    double omega = MathUtil.clamp(angle * VisionConstants.ROTATION_KP,
        -VisionConstants.MAX_ANGULAR_SPEED, VisionConstants.MAX_ANGULAR_SPEED);
    if (Math.abs(angle) < VisionConstants.ANGLE_TOLERANCE) {
      omega = 0.0;
    }
    double xSpeed = velocity.getX();
    double ySpeed = velocity.getY();
    if (rotateOnly || error.getNorm() < VisionConstants.POSITION_TOLERANCE) {
      xSpeed = 0.0;
      ySpeed = 0.0;
    }
    return ChassisSpeeds.fromFieldRelativeSpeeds(
        xSpeed, ySpeed, omega, robot.getRotation());
  }
}
