package frc.robot.navigation;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;

class TagNavigationTest {
  @Test void offsetsAreRelativeToTagFaceAndRobotLeft() {
    Pose2d goal = TagNavigation.alignmentPose(new Pose2d(4, 3, Rotation2d.kZero), 1, 0.5);
    assertEquals(5, goal.getX(), 1e-9);
    assertEquals(2.5, goal.getY(), 1e-9);
    assertEquals(Math.PI, Math.abs(goal.getRotation().getRadians()), 1e-9);
  }

  @Test void rotatedTagRotatesOffsetsToo() {
    Pose2d goal = TagNavigation.alignmentPose(new Pose2d(4, 3, Rotation2d.kCCW_Pi_2), 1, 0.5);
    assertEquals(4.5, goal.getX(), 1e-9);
    assertEquals(4, goal.getY(), 1e-9);
    assertEquals(-Math.PI / 2, goal.getRotation().getRadians(), 1e-9);
  }

  @Test void faceTagUsesFieldPositionWithoutCamera() {
    var heading = TagNavigation.facingHeading(new Pose2d(4, 3, Rotation2d.kZero),
        new Pose2d(4, 5, Rotation2d.kPi));
    assertEquals(Math.PI / 2, heading.getRadians(), 1e-9);
  }

  @Test void controllerUsesFusedHeadingForRobotRelativeOutput() {
    var speed = TagNavigation.speeds(new Pose2d(0, 0, Rotation2d.kCCW_Pi_2),
        new Pose2d(10, 0, Rotation2d.kCCW_Pi_2), false);
    assertEquals(0, speed.vxMetersPerSecond, 1e-9);
    assertEquals(-0.75, speed.vyMetersPerSecond, 1e-9);
    assertEquals(0, speed.omegaRadiansPerSecond, 1e-9);
  }

  @Test void rotationUsesShortestPathAcrossPiAndDoesNotTranslate() {
    var speed = TagNavigation.speeds(new Pose2d(0, 0, Rotation2d.fromDegrees(179)),
        new Pose2d(10, 10, Rotation2d.fromDegrees(-177)), true);
    assertEquals(0, speed.vxMetersPerSecond, 1e-9);
    assertEquals(0, speed.vyMetersPerSecond, 1e-9);
    assertTrue(speed.omegaRadiansPerSecond > 0 && speed.omegaRadiansPerSecond < 0.2);
  }

  @Test void diagonalTranslationHasVectorSpeedCap() {
    var speed = TagNavigation.speeds(new Pose2d(), new Pose2d(10, 10, Rotation2d.kPi), false);
    assertEquals(0.75, Math.hypot(speed.vxMetersPerSecond, speed.vyMetersPerSecond), 1e-9);
    assertTrue(Math.abs(speed.omegaRadiansPerSecond) <= 1.2);
  }

  @Test void translationStopsWhileHeadingFinishes() {
    var speed = TagNavigation.speeds(new Pose2d(),
        new Pose2d(0.04, 0, Rotation2d.kCCW_Pi_2), false);
    assertEquals(0, speed.vxMetersPerSecond, 1e-9);
    assertEquals(0, speed.vyMetersPerSecond, 1e-9);
    assertTrue(speed.omegaRadiansPerSecond > 0);
  }

  @Test void rotationStopsWhileTranslationFinishes() {
    var speed = TagNavigation.speeds(new Pose2d(),
        new Pose2d(1, 0, Rotation2d.fromDegrees(2)), false);
    assertTrue(speed.vxMetersPerSecond > 0);
    assertEquals(0, speed.omegaRadiansPerSecond, 1e-9);
  }

  @Test void invalidOffsetsFailBeforeDriving() {
    assertThrows(IllegalArgumentException.class, () -> {
      TagNavigation.alignmentPose(new Pose2d(), -1, 0);
    });
    assertThrows(IllegalArgumentException.class, () -> {
      TagNavigation.alignmentPose(new Pose2d(), 1, Double.NaN);
    });
  }
}
