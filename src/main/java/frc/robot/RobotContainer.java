package frc.robot;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.FieldTagNavigation;
import frc.robot.commands.SwerveDrive;
import frc.robot.subsystems.Swerve;
import frc.robot.subsystems.Vision;
import java.util.Set;

public class RobotContainer {

  private final Swerve swerve = new Swerve();
  private final Vision vision = new Vision((pose, timestamp, stdDevs) -> {
    swerve.addVisionMeasurement(pose, timestamp, stdDevs);
  });

  private final SendableChooser<String> autonomousChooser = new SendableChooser<>();
  private final int[] idSequence = {25, 26};

  private final CommandXboxController driverController =
      new CommandXboxController(Constants.OperatorConstants.kDriverControllerPort);

  private final SwerveDrive swerveDrive =
      new SwerveDrive(
          swerve,
          () -> -driverController.getLeftY(),
          () -> -driverController.getLeftX(),
          () -> -driverController.getRightX(),
          () -> driverController.getHID().isConnected());

  public RobotContainer() {
    DataLogManager.start();
    DriverStation.startDataLog(DataLogManager.getLog());

    // 0.0 = no external mechanism load (100% swerve power available); 1.0 = max external load
    SmartDashboard.putNumber("Power/ExternalLoadOverride", 0.0);
    swerve.setExternalLoadSupplier(this::computeExternalLoadDemand);
    swerve.setDetectedTagsSupplier(vision::getActiveDetectedTagPoses);

    autonomousChooser.setDefaultOption("Do nothing", "NONE");
    autonomousChooser.addOption("Forward 0.5 m/s for 5 seconds", "FORWARD");
    autonomousChooser.addOption("Direct tag sequence (clear field only)", "TAG_SEQUENCE");
    SmartDashboard.putData("Auto/Mode", autonomousChooser);

    swerve.setDefaultCommand(swerveDrive);

    driverController.x()
        .and(this::teleopControllerReady)
        .toggleOnTrue(
            alignToSeenTag(1.0, 0.5)
                .until(() -> !teleopControllerReady()));

    driverController.b()
        .and(this::teleopControllerReady)
        .toggleOnTrue(
            alignToTag(25, 1.0, 0.5)
                .until(() -> !teleopControllerReady()));

    // Toggle Y: after 0.5s delay, reset swerve wheels to face default forward (0 rad)
    driverController.y()
        .and(this::teleopControllerReady)
        .toggleOnTrue(
            Commands.waitSeconds(0.5)
                .andThen(Commands.run(swerve::resetWheelsToForward, swerve))
                .until(() -> !teleopControllerReady())
                .finallyDo(swerve::stop));

    driverController.a()
        .and(this::teleopControllerReady)
        .toggleOnTrue(
            faceTag(25)
                .until(() -> !teleopControllerReady()));

    driverController.leftBumper()
        .and(() -> DriverStation.isDisabled() || DriverStation.isTeleopEnabled())
        .onTrue(Commands.runOnce(this::resetHeadingWhenNeutral).ignoringDisable(true));

    driverController.rightBumper()
        .and(DriverStation::isTeleopEnabled)
        .onTrue(Commands.runOnce(swerveDrive::toggleDriveMode));
  }

  private double computeExternalLoadDemand() {
    double manualLoad = SmartDashboard.getNumber("Power/ExternalLoadOverride", 0.0);
    if (!Double.isFinite(manualLoad)) {
      return 0.0;
    }
    return MathUtil.clamp(manualLoad, 0.0, 1.0);
  }

  public Command faceTag(int tagId) {
    return new FieldTagNavigation(swerve, vision, tagId, true, 1.0, 0.0);
  }

  public FieldTagNavigation alignToTag(int tagId, double distance, double left) {
    return new FieldTagNavigation(swerve, vision, tagId, false, distance, left);
  }

  public FieldTagNavigation alignToSeenTag(double distance, double left) {
    return new FieldTagNavigation(swerve, vision, -1, false, distance, left);
  }

  /** Clear routes only abort on failure */
  public Command runTagSequence(int[] tagIds) {
    return runTagSequence(tagIds, 1.0, 0.5);
  }

  public Command runTagSequence(int[] tagIds, double distance, double left) {
    if (tagIds == null || tagIds.length == 0) {
      return Commands.runOnce(() -> {
        swerve.stop();
        SmartDashboard.putString("Sequence/Status", "Empty tag sequence");
      });
    }

    int[] copy = tagIds.clone();
    return Commands.sequence(
            Commands.runOnce(() -> {
              SmartDashboard.putBoolean("Sequence/Active", true);
              SmartDashboard.putNumber("Sequence/TotalSteps", copy.length);
              SmartDashboard.putString("Sequence/Status", "Starting");
            }),
            tagSequence(copy, 0, distance, left))
        .finallyDo((interrupted) -> {
          swerve.stop();
          SmartDashboard.putBoolean("Sequence/Active", false);
          SmartDashboard.putNumber("Sequence/CurrentStep", -1);
          SmartDashboard.putNumber("Sequence/CurrentTagId", -1);
          if (interrupted) {
            SmartDashboard.putString("Sequence/Status", "Canceled");
          }
        });
  }

  private Command tagSequence(int[] tagIds, int index, double distance, double left) {
    if (index >= tagIds.length) {
      return Commands.runOnce(() ->
          SmartDashboard.putString("Sequence/Status", "Complete"));
    }

    int targetTagId = tagIds[index];
    FieldTagNavigation leg = alignToTag(targetTagId, distance, left);

    Command updateStep = Commands.runOnce(() -> {
      SmartDashboard.putNumber("Sequence/CurrentStep", index + 1);
      SmartDashboard.putNumber("Sequence/CurrentTagId", targetTagId);
      SmartDashboard.putString("Sequence/Status", "Moving to tag " + targetTagId);
    });

    Command nextStep = Commands.defer(() -> {
      if (!leg.succeeded()) {
        swerve.stop();
        SmartDashboard.putString("Sequence/Status", "Aborted at tag " + targetTagId);
        return Commands.none();
      }
      return tagSequence(tagIds, index + 1, distance, left);
    }, Set.of(swerve));

    return updateStep.andThen(leg).andThen(nextStep);
  }

  private void resetHeadingWhenNeutral() {
    if (swerveDrive.controlsNeutral()) {
      swerve.resetHeading();
    } else {
      DriverStation.reportWarning(
          "Center the sticks and stop before resetting heading.",
          false
      );
    }
  }

  private boolean teleopControllerReady() {
    return DriverStation.isTeleopEnabled()
        && driverController.getHID().isConnected();
  }

  public Command getAutonomousCommand() {
    String selected = autonomousChooser.getSelected();

    if ("TAG_SEQUENCE".equals(selected)) {
      return runTagSequence(idSequence)
          .until(() -> !DriverStation.isAutonomousEnabled() || !swerve.isReady())
          .finallyDo(swerve::stop);
    }

    if ("FORWARD".equals(selected)) {
      return swerve
          .run(() -> swerve.drive(new ChassisSpeeds(0.5, 0.0, 0.0)))
          .withTimeout(5.0)
          .until(() -> !DriverStation.isAutonomousEnabled() || !swerve.isReady())
          .finallyDo(swerve::stop);
    }

    return swerve.runOnce(swerve::stop);
  }
}
