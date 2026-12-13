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

  private boolean hasLimiterTimestamp;

  private boolean fieldRelativeMode = true;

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

  @Override
  public void initialize() {
    stopAndResetDrive("Drive starting");
  }

  @Override
  public void execute() {
    double forward = forwardSupplier.getAsDouble();
    double strafe = strafeSupplier.getAsDouble();
    double rotation = rotationSupplier.getAsDouble();
    boolean controllerConnected = controllerConnectedSupplier.getAsBoolean();

    double accelScale = swerve.getAccelerationSlewScale();
    inputLimiter.setAccelerationRateScale(accelScale);

    SmartDashboard.putBoolean("Drive/FieldRelativeMode", fieldRelativeMode);
    SmartDashboard.putBoolean("Drive/ControllerConnected", controllerConnected);
    SmartDashboard.putNumber("Drive/ForwardInput", forward);
    SmartDashboard.putNumber("Drive/StrafeInput", strafe);
    SmartDashboard.putNumber("Drive/RotationInput", rotation);
    SmartDashboard.putNumber("Drive/VariableAccelScale", inputLimiter.getAccelerationRateScale());

    String blockedReason = getBlockedReason(forward, strafe, rotation, controllerConnected);
    if (blockedReason != null) {
      stopAndResetDrive(blockedReason);
      SmartDashboard.putString("Drive/LastBlockedReason", blockedReason);
      return;
    }

    double now = Timer.getFPGATimestamp();
    double loopGap = hasLimiterTimestamp ? now - lastLimiterTimestampSeconds : 0.0;
    SmartDashboard.putNumber("Drive/LoopElapsedSeconds", loopGap);
    if (hasLimiterTimestamp && loopGap >= Constants.SwerveConstants.kMotorSafetyExpirationSeconds) {
      loopGapCount++;
      SmartDashboard.putNumber("Drive/LoopGapCount", loopGapCount);
      SmartDashboard.putString("Drive/LastBlockedReason", "Drive loop gap: ramp restarted");
      swerve.stop();
      resetLimiters();
      updateDashboard(new ChassisSpeeds());
      SmartDashboard.putString("Drive/Status", "Drive loop gap: ramp restarted");
      return;
    }

    SmartDashboard.putString("Drive/Status", "Ready");
    ChassisSpeeds requestedSpeeds = getSpeeds(forward, strafe, rotation, now);
    updateDashboard(requestedSpeeds);

    if (fieldRelativeMode) {
      if (!swerve.driveOperatorRelative(requestedSpeeds)) {
        stopAndResetDrive("Drivetrain rejected command");
      }
    } else {
      if (!swerve.drive(requestedSpeeds)) {
        stopAndResetDrive("Drivetrain rejected command");
      }
    }
  }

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
      resetLimiters();
    }
    fieldRelativeMode = !fieldRelativeMode;
    SmartDashboard.putBoolean("Drive/FieldRelativeMode", fieldRelativeMode);
  }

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

  private ChassisSpeeds getSpeeds(double forward, double strafe, double rotation, double now) {
    double elapsedSeconds = hasLimiterTimestamp
        ? Math.max(0.0, now - lastLimiterTimestampSeconds)
        : Constants.kLoopPeriodSeconds;
    lastLimiterTimestampSeconds = now;
    hasLimiterTimestamp = true;
    return inputLimiter.calculate(forward, strafe, rotation, elapsedSeconds);
  }

  private void stopAndResetDrive(String reason) {
    SmartDashboard.putString("Drive/Status", reason);
    swerve.stop();
    resetLimiters();
    updateDashboard(new ChassisSpeeds());
  }

  private void resetLimiters() {
    inputLimiter.reset();
    lastLimiterTimestampSeconds = Timer.getFPGATimestamp();
    hasLimiterTimestamp = false;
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
    stopAndResetDrive("Drive command ended");
  }
}
