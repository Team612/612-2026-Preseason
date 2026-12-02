package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.navigation.FieldDrive;
import java.util.Optional;
import org.junit.jupiter.api.Test;

class FieldTagNavigationTest {
  private static class Drive implements FieldDrive {
    boolean localized;
    boolean ready = true;
    boolean acceptsDrive = true;
    Pose2d pose = new Pose2d();
    int outputs;
    int stops;
    public Pose2d getPose() {
      return pose;
    }
    public boolean hasFieldPose() {
      return localized;
    }
    public boolean isReady() {
      return ready;
    }
    public boolean drive(ChassisSpeeds speeds) {
      outputs++;
      return acceptsDrive;
    }
    public void stop() {
      stops++;
    }
    public void setNavigationGoal(Pose2d pose) {
    }
  }
  private final Drive drive = new Drive();
  private double time;
  private boolean enabled = true;
  private FieldTagNavigation command(int id) {
    return new FieldTagNavigation(drive,
        tagId -> {
          if (tagId == 25) {
            return Optional.of(new Pose3d());
          }
          return Optional.empty();
        },
        id, false, 1.0, 0.5,
        () -> {
          return time;
        },
        () -> {
          return enabled;
        });
  }

  @Test void noMotionBeforeLocalizationAndNoCameraNeededAfterFix() {
    var command = command(25);
    command.initialize();
    command.execute();
    assertEquals(0, drive.outputs);
    assertFalse(command.isFinished());
    drive.localized = true;
    command.execute();
    assertEquals(1, drive.outputs);
    drive.localized = false;
    command.execute();
    assertEquals(1, drive.outputs);
    assertTrue(drive.stops >= 3);
  }

  @Test void invalidTagFinishesWithoutOutput() {
    var command = command(99);
    command.initialize();
    command.execute();
    assertTrue(command.isFinished());
    assertFalse(command.succeeded());
    assertEquals(0, drive.outputs);
  }

  @Test void timeoutCannotCountAsSuccessfulLeg() {
    var command = command(25);
    command.initialize();
    time = 31;
    command.execute();
    assertTrue(command.isFinished());
    assertFalse(command.succeeded());
    assertEquals(0, drive.outputs);
  }

  @Test void disabledAndRejectedDriveAbort() {
    var command = command(25);
    command.initialize();
    enabled = false;
    command.execute();
    assertTrue(command.isFinished());
    assertEquals(0, drive.outputs);
    enabled = true;
    drive.localized = true;
    drive.acceptsDrive = false;
    command.initialize();
    command.execute();
    assertTrue(command.isFinished());
    assertFalse(command.succeeded());
  }

  @Test void successRequiresContinuousDwellAndCancellationStops() {
    drive.localized = true;
    drive.pose = new Pose2d(1, -0.5, Rotation2d.kPi);
    var command = command(25);
    command.initialize();
    command.execute();
    assertFalse(command.isFinished());
    time = 0.3;
    command.execute();
    assertTrue(command.succeeded());
    int before = drive.stops;
    command.end(true);
    assertEquals(before + 1, drive.stops);
  }
  @Test void smallPoseNoiseDoesNotRestartFinalApproach() {
    drive.localized = true;
    drive.pose = new Pose2d(1, -0.5, Rotation2d.fromDegrees(177.1));
    var command = command(25);
    command.initialize();
    command.execute();
    int outputs = drive.outputs;
    time = 0.1;
    drive.pose = new Pose2d(1, -0.5, Rotation2d.fromDegrees(176.9));
    command.execute();
    assertEquals(outputs, drive.outputs);
    assertFalse(command.succeeded());
    time = 0.3;
    command.execute();
    assertFalse(command.succeeded());
    drive.pose = new Pose2d(1, -0.5, Rotation2d.fromDegrees(177.1));
    command.execute();
    assertTrue(command.succeeded());
  }

  @Test void realDriftRestartsCorrectionAndDwell() {
    drive.localized = true;
    drive.pose = new Pose2d(1, -0.5, Rotation2d.kPi);
    var command = command(25);
    command.initialize();
    command.execute();
    time = 0.1;
    drive.pose = new Pose2d(1.1, -0.5, Rotation2d.kPi);
    command.execute();
    assertEquals(1, drive.outputs);
    time = 0.2;
    drive.pose = new Pose2d(1, -0.5, Rotation2d.kPi);
    command.execute();
    time = 0.3;
    command.execute();
    assertFalse(command.succeeded());
    time = 0.5;
    command.execute();
    assertTrue(command.succeeded());
  }

}
