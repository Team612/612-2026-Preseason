package frc.robot;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.FieldTagNavigation;
import frc.robot.commands.SwerveDrive;
import frc.robot.subsystems.Swerve;
import frc.robot.subsystems.Vision;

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
          // Axes forward left counterclockwise
          () -> {
            return -driverController.getLeftY();
          },
          () -> {
            return -driverController.getLeftX();
          },
          () -> {
            return -driverController.getRightX();
          },
          () -> {
            return driverController.getHID().isConnected();
          });

    public RobotContainer() {
        DataLogManager.start();
        DriverStation.startDataLog(DataLogManager.getLog());

        autonomousChooser.setDefaultOption("Do nothing", "NONE");
        autonomousChooser.addOption("Forward 0.5 m/s for 5 seconds", "FORWARD");
        autonomousChooser.addOption("Direct tag sequence (clear field only)", "TAG_SEQUENCE");
        SmartDashboard.putData("Auto/Mode", autonomousChooser);

        for (int id = 1; id <= 32; id++) {
            final int tagId = id;
            vision.getTagPose(id).ifPresent(pose -> {
              swerve.getField().getObject("Tag" + tagId).setPose(pose.toPose2d());
            });
        }
        swerve.setDefaultCommand(swerveDrive);

        driverController.x()
            .and(() -> {
              return teleopControllerReady();
            })
            .toggleOnTrue(
                alignToTag(25, 1.0, 0.5)
                    .until(() -> {
                      return !teleopControllerReady();
                    }));

        driverController.y()
            .and(() -> {
              return teleopControllerReady();
            })
            .toggleOnTrue(
                runTagSequence(idSequence)
                    .until(() -> {
                      return !teleopControllerReady();
                    }));

        driverController.a()
            .and(() -> {
              return teleopControllerReady();
            })
            .toggleOnTrue(
                faceTag(25)
                    .until(() -> {
                      return !teleopControllerReady();
                    }));

        driverController.leftBumper()
            .and(() -> {
              return DriverStation.isDisabled() || DriverStation.isTeleopEnabled();
            })
            .onTrue(Commands.runOnce(() -> {
              resetHeadingWhenNeutral();
            }).ignoringDisable(true));

        driverController.rightBumper()
            .and(() -> {
              return DriverStation.isTeleopEnabled();
            })
            .onTrue(Commands.runOnce(() -> {
              swerveDrive.toggleDriveMode();
            }));
    }

    public Command faceTag(int tagId) {
        return new FieldTagNavigation(swerve, vision, tagId, true, 1.0, 0.0);
    }

    public FieldTagNavigation alignToTag(int tagId, double distance, double left) {
        return new FieldTagNavigation(swerve, vision, tagId, false, distance, left);
    }

    /** Clear routes only abort on failure */
    public Command runTagSequence(int[] tagIds) {
        return tagSequence(tagIds.clone(), 0).finallyDo(() -> {
          swerve.stop();
        });
    }

    private Command tagSequence(int[] tagIds, int index) {
        if (index >= tagIds.length) {
          return Commands.none();
        }
        var leg = alignToTag(tagIds[index], 1.0, 0.5);
        return leg.andThen(tagSequence(tagIds, index + 1).onlyIf(() -> {
          return leg.succeeded();
        }));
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
                .until(() -> {
                  return !DriverStation.isAutonomousEnabled() || !swerve.isReady();
                })
                .finallyDo(() -> {
                  swerve.stop();
                });
        }

        if ("FORWARD".equals(selected)) {
            return swerve
                .run(() -> {
                  swerve.drive(new ChassisSpeeds(0.5, 0.0, 0.0));
                })
                .withTimeout(5.0)
                .until(() -> {
                  return !DriverStation.isAutonomousEnabled() || !swerve.isReady();
                })
                .finallyDo(() -> {
                  swerve.stop();
                });
        }

        return swerve.runOnce(() -> {
          swerve.stop();
        });
    }

}
