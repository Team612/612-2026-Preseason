package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants;

final class DriveInputLimiter {
  private Translation2d limitedTranslation = new Translation2d();
  private double limitedRotation;
  private double accelerationRateScale = 1.0;

  void setAccelerationRateScale(double scale) {
    if (!Double.isFinite(scale)) {
      this.accelerationRateScale = 0.0;
      return;
    }
    this.accelerationRateScale = MathUtil.clamp(scale, 0.0, 1.0);
  }

  double getAccelerationRateScale() {
    return accelerationRateScale;
  }

  ChassisSpeeds calculate(double forward, double strafe, double rotation, double elapsedSeconds) {
    if (!Double.isFinite(forward) || !Double.isFinite(strafe)
        || !Double.isFinite(rotation)) {
      reset();
      return new ChassisSpeeds();
    }
    if (Double.isFinite(elapsedSeconds)) {
      elapsedSeconds = MathUtil.clamp(
          elapsedSeconds, 0.0, Constants.OperatorConstants.kMaxLimiterStepSeconds);
    } else {
      elapsedSeconds = 0.0;
    }
    double deadband = Constants.OperatorConstants.kDeadband;
    forward = MathUtil.clamp(forward, -1.0, 1.0);
    strafe = MathUtil.clamp(strafe, -1.0, 1.0);
    double stickMagnitude = Math.hypot(forward, strafe);
    if (stickMagnitude <= deadband) {
      forward = 0.0;
      strafe = 0.0;
    } else {
      double scale = MathUtil.applyDeadband(Math.min(stickMagnitude, 1.0), deadband)
          / stickMagnitude;
      forward = forward * scale;
      strafe = strafe * scale;
    }
    rotation = MathUtil.applyDeadband(MathUtil.clamp(rotation, -1.0, 1.0), deadband);

    double radius = Math.hypot(Constants.SwerveConstants.kWheelBaseMeters / 2.0,
        Constants.SwerveConstants.kTrackWidthMeters / 2.0);
    double translationDemand = Math.hypot(forward * Constants.OperatorConstants.kForwardSpeedScale,
        strafe * Constants.OperatorConstants.kStrafeSpeedScale);
    double rotationDemand = Math.abs(rotation * Constants.OperatorConstants.kRotationSpeedScale)
        * Constants.SwerveConstants.kMaxAngularSpeedRadPerSec * radius
        / Constants.SwerveConstants.kMaxSpeedMetersPerSecond;
    double scale = Math.max(1.0, translationDemand + rotationDemand);
    forward = forward / scale;
    strafe = strafe / scale;
    rotation = rotation / scale;

    Translation2d requestedTranslation = new Translation2d(forward, strafe);
    Translation2d change = requestedTranslation.minus(limitedTranslation);
    // Faster braking only for same-direction slowdowns
    double cross = requestedTranslation.getX() * limitedTranslation.getY()
        - requestedTranslation.getY() * limitedTranslation.getX();
    double dot = requestedTranslation.getX() * limitedTranslation.getX()
        + requestedTranslation.getY() * limitedTranslation.getY();
    boolean translationBraking = requestedTranslation.getNorm() <= limitedTranslation.getNorm()
        && dot >= 0.0 && Math.abs(cross) < 1e-9;
    boolean rotationBraking = Math.abs(rotation) <= Math.abs(limitedRotation)
        && rotation * limitedRotation >= 0.0;

    double accelScale = Math.max(0.05, accelerationRateScale);
    double translationRate = translationBraking
        ? Constants.OperatorConstants.kTranslationReleaseSlewRatePerSecond
        : Constants.OperatorConstants.kTranslationSlewRatePerSecond * accelScale;
    double rotationRate = rotationBraking
        ? Constants.OperatorConstants.kRotationReleaseSlewRatePerSecond
        : Constants.OperatorConstants.kRotationSlewRatePerSecond * accelScale;

    double rotationChange = rotation - limitedRotation;
    double translationSeconds = translationRate > 0.0 ? change.getNorm() / translationRate : 0.0;
    double rotationSeconds = rotationRate > 0.0 ? Math.abs(rotationChange) / rotationRate : 0.0;

    double translationAccelerationSeconds = translationBraking ? 0.0 : translationSeconds;
    double rotationAccelerationSeconds = rotationBraking ? 0.0 : rotationSeconds;
    double accelerationSeconds = translationAccelerationSeconds + rotationAccelerationSeconds;

    double translationFraction = translationBraking
        ? rampFraction(elapsedSeconds, translationSeconds)
        : rampFraction(elapsedSeconds, accelerationSeconds);
    double rotationFraction = rotationBraking
        ? rampFraction(elapsedSeconds, rotationSeconds)
        : rampFraction(elapsedSeconds, accelerationSeconds);

    limitedTranslation = limitedTranslation.plus(change.times(translationFraction));
    limitedRotation = limitedRotation + (rotationChange * rotationFraction);
    return new ChassisSpeeds(
        limitedTranslation.getX()
            * Constants.OperatorConstants.kForwardSpeedScale
            * Constants.SwerveConstants.kMaxSpeedMetersPerSecond,
        limitedTranslation.getY()
            * Constants.OperatorConstants.kStrafeSpeedScale
            * Constants.SwerveConstants.kMaxSpeedMetersPerSecond,
        limitedRotation
            * Constants.OperatorConstants.kRotationSpeedScale
            * Constants.SwerveConstants.kMaxAngularSpeedRadPerSec);
  }

  private static double rampFraction(double elapsedSeconds, double requiredSeconds) {
    if (requiredSeconds > 0.0) {
      return Math.min(1.0, elapsedSeconds / requiredSeconds);
    }
    return 1.0;
  }

  void rotateReferenceFrame(Rotation2d rotation) {
    if (rotation == null || !Double.isFinite(rotation.getRadians())) {
      return;
    }
    double forwardScale = Constants.OperatorConstants.kForwardSpeedScale;
    double strafeScale = Constants.OperatorConstants.kStrafeSpeedScale;
    if (Math.abs(forwardScale) < 1e-9 || Math.abs(strafeScale) < 1e-9) {
      reset();
      return;
    }
    Translation2d scaled = new Translation2d(
        limitedTranslation.getX() * forwardScale,
        limitedTranslation.getY() * strafeScale).rotateBy(rotation);
    limitedTranslation = new Translation2d(
        scaled.getX() / forwardScale,
        scaled.getY() / strafeScale);
  }

  void reset() {
    limitedTranslation = new Translation2d();
    limitedRotation = 0.0;
  }
}
