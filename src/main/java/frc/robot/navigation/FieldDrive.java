package frc.robot.navigation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Subsystem;
import java.util.List;

public interface FieldDrive extends Subsystem {
  boolean isReady();

  boolean hasFieldPose();

  Pose2d getPose();

  boolean drive(ChassisSpeeds robotRelativeSpeeds);

  void stop();

  default void setNavigationGoal(Pose2d pose) {}

  default void setPlannedPath(List<Pose2d> poses) {}
}
