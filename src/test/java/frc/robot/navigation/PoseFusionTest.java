package frc.robot.navigation;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import frc.robot.Constants;
import org.junit.jupiter.api.Test;

class PoseFusionTest {
  private SwerveModulePosition[] wheels(double distance) {
    return new SwerveModulePosition[] {
      new SwerveModulePosition(distance, Rotation2d.kZero),
      new SwerveModulePosition(distance, Rotation2d.kZero),
      new SwerveModulePosition(distance, Rotation2d.kZero),
      new SwerveModulePosition(distance, Rotation2d.kZero)};
  }
  private SwerveDrivePoseEstimator estimator() {
    return new SwerveDrivePoseEstimator(Constants.swerveKinematics, Rotation2d.kZero,
        wheels(0), new Pose2d(), Constants.VisionConstants.kOdometryStdDevs,
        Constants.VisionConstants.kMultiTagStdDevs);
  }

  @Test void delayedVisionCorrectionPreservesTravelAfterExposure() {
    var fusion = estimator();
    fusion.updateWithTime(1, Rotation2d.kZero, wheels(0));
    fusion.updateWithTime(1.1, Rotation2d.kZero, wheels(1));
    fusion.updateWithTime(1.2, Rotation2d.kZero, wheels(2));
    fusion.addVisionMeasurement(new Pose2d(3, 0, Rotation2d.kZero), 1.1,
        Constants.VisionConstants.kMultiTagStdDevs);
    // Retain travel after the camera exposure
    assertTrue(fusion.getEstimatedPosition().getX() > 3);
    assertTrue(fusion.getEstimatedPosition().getX() < 4);
  }

  @Test void confidentTagsCorrectMoreThanUncertainTags() {
    var confident = estimator();
    var uncertain = estimator();
    confident.updateWithTime(1, Rotation2d.kZero, wheels(0));
    uncertain.updateWithTime(1, Rotation2d.kZero, wheels(0));
    Pose2d measurement = new Pose2d(1, 0, Rotation2d.kZero);
    confident.addVisionMeasurement(measurement, 1, Constants.VisionConstants.kMultiTagStdDevs);
    uncertain.addVisionMeasurement(measurement, 1, VecBuilder.fill(4, 4, 8));
    assertTrue(confident.getEstimatedPosition().getX() > 0.5);
    assertTrue(confident.getEstimatedPosition().getX() > uncertain.getEstimatedPosition().getX());
  }
}
