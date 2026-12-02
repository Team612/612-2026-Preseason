package frc.robot.commands;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants;
import frc.robot.subsystems.Swerve;
import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

public class SwerveDrive extends Command {

  private final Swerve swerve;

  private final DoubleSupplier forwardSupplier;

  private final DoubleSupplier strafeSupplier;

  private final DoubleSupplier rotationSupplier;

  private final BooleanSupplier controllerConnectedSupplier;

  private final DriveInputLimiter inputLimiter = new DriveInputLimiter();

  private double lastLimiterTimestampSeconds;

  private boolean fieldRelativeMode = true;

  private boolean waitingForNeutral = true;
  private boolean hardwareBlocked;
  private int loopGapCount;

  public SwerveDrive(
      Swerve swerve,
      DoubleSupplier forwardSupplier,
      DoubleSupplier strafeSupplier,
      DoubleSupplier rotationSupplier,
      BooleanSupplier controllerConnectedSupplier) {
    this.swerve = Objects.requireNonNull(swerve);
    this.forwardSupplier = Objects.requireNonNull(forwardSupplier);
    this.strafeSupplier = Objects.requireNonNull(strafeSupplier);
    this.rotationSupplier = Objects.requireNonNull(rotationSupplier);
    this.controllerConnectedSupplier = Objects.requireNonNull(controllerConnectedSupplier);
    addRequirements(this.swerve);
  }

  /** Require neutral at startup */
  @Override
  public void initialize() {
    hardwareBlocked = false;
    stopAndRequireNeutral("Center sticks to arm drive");
  }

  @Override
  public void execute() {
    double forward = forwardSupplier.getAsDouble();

    double strafe = strafeSupplier.getAsDouble();
    double rotation = rotationSupplier.getAsDouble();
    boolean controllerConnected = controllerConnectedSupplier.getAsBoolean();

    SmartDashboard.putBoolean("Drive/FieldRelativeMode", fieldRelativeMode);
    SmartDashboard.putBoolean("Drive/ControllerConnected", controllerConnected);
    SmartDashboard.putNumber("Drive/ForwardInput", forward);
    SmartDashboard.putNumber("Drive/StrafeInput", strafe);
    SmartDashboard.putNumber("Drive/RotationInput", rotation);

    String blockedReason = getBlockedReason(forward, strafe, rotation, controllerConnected);
    if (blockedReason != null) {
      // Fresh neutral after reconnect retain through faults
      boolean trustedInput = DriverStation.isTeleopEnabled() && controllerConnected
          && Double.isFinite(forward) && Double.isFinite(strafe) && Double.isFinite(rotation);
      if (!hardwareBlocked || !trustedInput) {
        waitingForNeutral = true;
      }
      hardwareBlocked = true;
      if (trustedInput && inputsNeutral(forward, strafe, rotation)) {
        waitingForNeutral = false;
      }
      swerve.stop();
      resetLimiters();
      SmartDashboard.putBoolean("Drive/WaitingForNeutral", waitingForNeutral);
      SmartDashboard.putString("Drive/Status", blockedReason);
      SmartDashboard.putString("Drive/LastBlockedReason", blockedReason);
      updateDashboard(new ChassisSpeeds());
      return;
    }
    hardwareBlocked = false;

    double loopGap = Timer.getFPGATimestamp() - lastLimiterTimestampSeconds;
    SmartDashboard.putNumber("Drive/LoopElapsedSeconds", loopGap);
    if (loopGap >= Constants.SwerveConstants.kMotorSafetyExpirationSeconds) {
      // Reset ramps after watchdog gaps
      loopGapCount++;
      SmartDashboard.putNumber("Drive/LoopGapCount", loopGapCount);
      SmartDashboard.putString("Drive/LastBlockedReason", "Drive loop gap: ramp restarted");
      swerve.stop();
      resetLimiters();
      updateDashboard(new ChassisSpeeds());
      SmartDashboard.putString("Drive/Status", "Drive loop gap: ramp restarted");
      return;
    }

    if (waitingForNeutral) {
      resetLimiters();
      swerve.stop();
      if (inputsNeutral(forward, strafe, rotation)) {
        waitingForNeutral = false;
      }
      SmartDashboard.putBoolean("Drive/WaitingForNeutral", waitingForNeutral);
      if (waitingForNeutral) {
        SmartDashboard.putString("Drive/Status", "Center sticks to arm drive");
      } else {
        SmartDashboard.putString("Drive/Status", "Ready");
      }
      updateDashboard(new ChassisSpeeds());
      return;
    }

    SmartDashboard.putString("Drive/Status", "Ready");
    ChassisSpeeds requestedSpeeds = getSpeeds(forward, strafe, rotation);
    updateDashboard(requestedSpeeds);

    if (fieldRelativeMode) {
      if (!swerve.driveOperatorRelative(requestedSpeeds)) {
        stopAndRequireNeutral("Drivetrain rejected command");
      }
    } else {
      if (!swerve.drive(requestedSpeeds)) {
        stopAndRequireNeutral("Drivetrain rejected command");
      }
    }
  }

  /** Preserve demand across frame changes */
  public void toggleDriveMode() {
    var heading = swerve.getOperatorRelativeHeading();
    if (!fieldRelativeMode && heading == null) {
      DriverStation.reportWarning("Field-relative drive requires a valid gyro reading.", false);
      return;
    }
    if (heading != null) {
      if (fieldRelativeMode) {
        inputLimiter.rotateReferenceFrame(heading.unaryMinus());
      } else {
        inputLimiter.rotateReferenceFrame(heading);
      }
    } else {
      // Allow robot mode without heading
      resetLimiters();
    }
    fieldRelativeMode = !fieldRelativeMode;
    SmartDashboard.putBoolean("Drive/FieldRelativeMode", fieldRelativeMode);
  }

  // Require neutral for heading resets and SysId
  public boolean controlsNeutral() {
    double forward = forwardSupplier.getAsDouble();
    double strafe = strafeSupplier.getAsDouble();
    double rotation = rotationSupplier.getAsDouble();
    return controllerConnectedSupplier.getAsBoolean() && inputsNeutral(forward, strafe, rotation);
  }

  private static boolean inputsNeutral(double forward, double strafe, double rotation) {
    return Double.isFinite(forward) && Double.isFinite(strafe) && Double.isFinite(rotation)
        && Math.hypot(forward, strafe) <= Constants.OperatorConstants.kDeadband
        && Math.abs(rotation) <= Constants.OperatorConstants.kDeadband;
  }

  private String getBlockedReason(
      double forward, double strafe, double rotation, boolean controllerConnected) {
    if (!DriverStation.isTeleopEnabled()) {
      return "Teleop not enabled";
    }
    if (!controllerConnected) {
      return "Controller disconnected";
    }
    if (!Double.isFinite(forward) || !Double.isFinite(strafe) || !Double.isFinite(rotation)) {
      return "Invalid controller input";
    }
    if (!swerve.isReady()) {
      return "Modules not ready: check Swerve and module diagnostics";
    }
    if (fieldRelativeMode && !swerve.hasHeading()) {
      return "Field heading unavailable";
    }
    return null;
  }

  private ChassisSpeeds getSpeeds(double forward, double strafe, double rotation) {

    double now = Timer.getFPGATimestamp();
    double elapsedSeconds = Math.max(0.0, now - lastLimiterTimestampSeconds);
    lastLimiterTimestampSeconds = now;
    return inputLimiter.calculate(forward, strafe, rotation, elapsedSeconds);
  }

  private void stopAndRequireNeutral(String reason) {
    SmartDashboard.putString("Drive/Status", reason);
    waitingForNeutral = true;
    swerve.stop();
    resetLimiters();
    SmartDashboard.putBoolean("Drive/WaitingForNeutral", true);
    updateDashboard(new ChassisSpeeds());
  }

  private void resetLimiters() {
    inputLimiter.reset();
    lastLimiterTimestampSeconds = Timer.getFPGATimestamp();
  }

  private static void updateDashboard(ChassisSpeeds requestedSpeeds) {
    SmartDashboard.putNumber(
        "Drive/RequestedVxMetersPerSecond", requestedSpeeds.vxMetersPerSecond);
    SmartDashboard.putNumber(
        "Drive/RequestedVyMetersPerSecond", requestedSpeeds.vyMetersPerSecond);
    SmartDashboard.putNumber(
        "Drive/RequestedOmegaRadiansPerSecond", requestedSpeeds.omegaRadiansPerSecond);
  }

  @Override
  public void end(boolean interrupted) {
    stopAndRequireNeutral("Drive command ended");
  }
}
