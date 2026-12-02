package frc.robot.navigation;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj2.command.Subsystem;

// Field nav UI robot relative speeds 
public interface FieldDrive extends Subsystem {
  Pose2d getPose();
  boolean hasFieldPose();
  boolean isReady();
  boolean drive(ChassisSpeeds speeds);
  void stop();
  void setNavigationGoal(Pose2d pose);
}
