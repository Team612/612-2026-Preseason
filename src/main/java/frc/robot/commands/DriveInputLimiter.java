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
      forward = forward * (scale);
      strafe = strafe * (scale);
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
    forward = forward / (scale);
    strafe = strafe / (scale);
    rotation = rotation / (scale);

    Translation2d requestedTranslation = new Translation2d(forward, strafe);
    Translation2d change = requestedTranslation.minus(limitedTranslation);
    // Faster braking only for same direction slowdowns
    double cross = requestedTranslation.getX() * limitedTranslation.getY()
        - requestedTranslation.getY() * limitedTranslation.getX();
    double dot = requestedTranslation.getX() * limitedTranslation.getX()
        + requestedTranslation.getY() * limitedTranslation.getY();
    boolean translationBraking = requestedTranslation.getNorm() <= limitedTranslation.getNorm()
        && dot >= 0.0 && Math.abs(cross) < 1e-9;
    boolean rotationBraking = Math.abs(rotation) <= Math.abs(limitedRotation)
        && rotation * limitedRotation >= 0.0;

    double accelScale = Math.max(0.05, accelerationRateScale);
    double translationRate;
    if (translationBraking) {
      translationRate = Constants.OperatorConstants.kTranslationReleaseSlewRatePerSecond;
    } else {
      translationRate = Constants.OperatorConstants.kTranslationSlewRatePerSecond * accelScale;
    }
    double rotationRate;
    if (rotationBraking) {
      rotationRate = Constants.OperatorConstants.kRotationReleaseSlewRatePerSecond;
    } else {
      rotationRate = Constants.OperatorConstants.kRotationSlewRatePerSecond * accelScale;
    }
    double rotationChange = rotation - limitedRotation;
    double translationSeconds = 0.0;
    if (translationRate > 0.0) {
      translationSeconds = change.getNorm() / translationRate;
    }
    double rotationSeconds = 0.0;
    if (rotationRate > 0.0) {
      rotationSeconds = Math.abs(rotationChange) / rotationRate;
    }
    // Share acceleration brake independently
    double translationAccelerationSeconds;
    if (translationBraking) {
      translationAccelerationSeconds = 0.0;
    } else {
      translationAccelerationSeconds = translationSeconds;
    }
    double rotationAccelerationSeconds;
    if (rotationBraking) {
      rotationAccelerationSeconds = 0.0;
    } else {
      rotationAccelerationSeconds = rotationSeconds;
    }
    double accelerationSeconds = translationAccelerationSeconds + rotationAccelerationSeconds;
    double translationFraction;
    if (translationBraking) {
      translationFraction = rampFraction(elapsedSeconds, translationSeconds);
    } else {
      translationFraction = rampFraction(elapsedSeconds, accelerationSeconds);
    }
    double rotationFraction;
    if (rotationBraking) {
      rotationFraction = rampFraction(elapsedSeconds, rotationSeconds);
    } else {
      rotationFraction = rampFraction(elapsedSeconds, accelerationSeconds);
    }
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
    } else {
      return 1.0;
    }
  }

  void rotateReferenceFrame(Rotation2d rotation) {
    if (rotation == null || !Double.isFinite(rotation.getRadians())) {
      return;
    }
    Translation2d scaled = new Translation2d(
        limitedTranslation.getX() * Constants.OperatorConstants.kForwardSpeedScale,
        limitedTranslation.getY() * Constants.OperatorConstants.kStrafeSpeedScale).rotateBy(rotation);
    limitedTranslation = new Translation2d(
        scaled.getX() / Constants.OperatorConstants.kForwardSpeedScale,
        scaled.getY() / Constants.OperatorConstants.kStrafeSpeedScale);
  }

  void reset() {
    limitedTranslation = new Translation2d();
    limitedRotation = 0.0;
  }
}