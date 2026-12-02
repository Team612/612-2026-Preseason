package frc.robot.subsystems;

import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.sysid.SysIdRoutineLog;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import com.ctre.phoenix6.SignalLogger;
import frc.robot.Telemetry;
import java.util.Optional;
import java.util.function.DoubleSupplier;
import static edu.wpi.first.units.Units.*;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import java.util.HashSet;
import java.util.Set;

public class Swerve extends SubsystemBase implements frc.robot.navigation.FieldDrive {

  private static final SwerveDriveKinematics KINEMATICS = Constants.swerveKinematics;

  private final SwerveModule[] modules;

  private final boolean hardwareEnabled;

  private final Pigeon2 gyro =
      new Pigeon2(Constants.SwerveConstants.kPigeonCanId, Constants.SwerveConstants.kCanBus);

  private final SwerveDrivePoseEstimator odometry;
  private final edu.wpi.first.wpilibj.smartdashboard.Field2d field =
      new edu.wpi.first.wpilibj.smartdashboard.Field2d();
  private double lastFieldFix = Double.NEGATIVE_INFINITY;
  private double odometryStarted = Double.POSITIVE_INFINITY;

  private DoubleSupplier externalLoadSupplier = () -> 0.0;
  private double activeExternalLoad;
  private double activeSwervePowerScale = 1.0;
  private double activeAccelerationSlewScale = 1.0;
  private double activeVoltageSlewScale = 1.0;
  private double activeDriveSupplyLimitAmps = Constants.SwerveConstants.kDriveSupplyLimitAmps;

  public edu.wpi.first.wpilibj.smartdashboard.Field2d getField() {
    return field;
  }

  public void setNavigationGoal(Pose2d pose) {
    field.getObject("NavigationGoal").setPose(pose);
  }

  public boolean hasFieldPose() {
    return odometryInitialized && isReady()
        && Timer.getFPGATimestamp() - lastFieldFix < Constants.VisionConstants.kFieldPoseMaxAgeSeconds;
  }

  public void setExternalLoadSupplier(DoubleSupplier externalLoadSupplier) {
    if (externalLoadSupplier != null) {
      this.externalLoadSupplier = externalLoadSupplier;
    } else {
      this.externalLoadSupplier = () -> 0.0;
    }
  }

  public double getExternalLoadDemand() {
    double raw = 0.0;
    try {
      raw = externalLoadSupplier.getAsDouble();
    } catch (RuntimeException ex) {
      return 0.0;
    }
    if (!Double.isFinite(raw)) {
      return 0.0;
    }
    return MathUtil.clamp(raw, 0.0, 1.0);
  }

  public double getAvailableSwervePowerScale() {
    return activeSwervePowerScale;
  }

  public double getAccelerationSlewScale() {
    return activeAccelerationSlewScale;
  }

  public double getVoltageSlewScale() {
    return activeVoltageSlewScale;
  }

  private void updatePowerAllocation() {
    double externalLoad = getExternalLoadDemand();
    double remainingBudget = MathUtil.clamp(1.0 - externalLoad, 0.0, 1.0);

    double batteryVolts = RobotController.getBatteryVoltage();
    double voltageScale = 1.0;
    if (Double.isFinite(batteryVolts)) {
      if (batteryVolts <= Constants.PowerManagementConstants.kCriticalBatteryVolts) {
        voltageScale = Constants.PowerManagementConstants.kMinSwervePowerScale;
      } else if (batteryVolts < Constants.PowerManagementConstants.kLowBatteryThresholdVolts) {
        double span = Constants.PowerManagementConstants.kLowBatteryThresholdVolts
            - Constants.PowerManagementConstants.kCriticalBatteryVolts;
        double t = span > 1e-6
            ? (batteryVolts - Constants.PowerManagementConstants.kCriticalBatteryVolts) / span
            : 0.0;
        voltageScale = MathUtil.interpolate(
            Constants.PowerManagementConstants.kMinSwervePowerScale, 1.0, t);
      }
    }
    if (RobotController.isBrownedOut()) {
      voltageScale = Math.min(voltageScale, Constants.PowerManagementConstants.kMinSwervePowerScale);
    }

    double combinedShare = MathUtil.clamp(
        remainingBudget * voltageScale,
        Constants.PowerManagementConstants.kMinSwervePowerScale,
        1.0);

    double accelScale = MathUtil.interpolate(
        Constants.PowerManagementConstants.kMinAccelerationSlewScale, 1.0, combinedShare);
    double voltScale = MathUtil.interpolate(
        Constants.PowerManagementConstants.kMinVoltageSlewScale, 1.0, combinedShare);
    double supplyLimit = MathUtil.interpolate(
        Constants.SwerveConstants.kDriveSupplyLimitAmps
            * Constants.PowerManagementConstants.kMinDriveSupplyCurrentScale,
        Constants.SwerveConstants.kDriveSupplyLimitAmps,
        combinedShare);

    activeExternalLoad = externalLoad;
    activeSwervePowerScale = combinedShare;
    activeAccelerationSlewScale = MathUtil.clamp(accelScale, 0.05, 1.0);
    activeVoltageSlewScale = MathUtil.clamp(voltScale, 0.05, 1.0);
    activeDriveSupplyLimitAmps = MathUtil.clamp(
        supplyLimit, 5.0, Constants.SwerveConstants.kDriveSupplyLimitAmps);

    for (SwerveModule module : modules) {
      module.applyVariablePowerLimits(activeVoltageSlewScale, activeDriveSupplyLimitAmps);
    }
  }

  private final Telemetry telemetry = new Telemetry(Constants.SwerveConstants.kMaxSpeedMetersPerSecond);
  private double lastTelemetryTimestamp;
  private boolean characterizationFailed;
  private boolean operatorPerspectiveApplied;
  private Rotation2d operatorPerspective = Rotation2d.kZero;

  private ChassisSpeeds commandedSpeeds = new ChassisSpeeds();

  private int telemetryCycleCount;

  private boolean odometryInitialized;

  private boolean headingResetPending;

  private boolean previousModulesReady = true;

  private Rotation2d headingOffset = Rotation2d.kZero;

  private boolean headingResetRequired;

  public Swerve() {
    gyro.hasResetOccurred();
    var yawStatus = gyro.getYaw().setUpdateFrequency(
        Constants.SwerveConstants.kSensorUpdateFrequencyHz);
    if (!yawStatus.isOK()) {
      DriverStation.reportWarning("Pigeon yaw update configuration failed: " + yawStatus, false);
    }
    var gyroBusStatus = gyro.optimizeBusUtilization();
    if (!gyroBusStatus.isOK()) {
      DriverStation.reportWarning("Pigeon bus optimization failed: " + gyroBusStatus, false);
    }
    Constants.ModuleConfiguration[] configurations = {
      Constants.SwerveConstants.kFrontLeft,
      Constants.SwerveConstants.kFrontRight,
      Constants.SwerveConstants.kRearLeft,
      Constants.SwerveConstants.kRearRight
    };
    boolean validIds = true;
    Set<Integer> motorIds = new HashSet<>();
    Set<Integer> encoderIds = new HashSet<>();
    for (Constants.ModuleConfiguration configuration : configurations) {
      if (configuration == null || !configuration.hasValidIds()
          || !motorIds.add(configuration.driveCanId())
          || !motorIds.add(configuration.turnCanId())
          || !encoderIds.add(configuration.encoderCanId())) {
        validIds = false;
      }
    }
    hardwareEnabled = validIds;
    if (!hardwareEnabled) {
      DriverStation.reportError(

          "Swerve outputs disabled: CAN IDs must be 0 to 62, with unique Talon FX IDs and unique CANcoder IDs.",
          false);
    }
    modules = new SwerveModule[] {
      new SwerveModule("FrontLeft", configurations[0], hardwareEnabled),
      new SwerveModule("FrontRight", configurations[1], hardwareEnabled),
      new SwerveModule("RearLeft", configurations[2], hardwareEnabled),
      new SwerveModule("RearRight", configurations[3], hardwareEnabled)
    };

    SwerveModulePosition[] initialPositions = new SwerveModulePosition[modules.length];
    for (int index = 0; index < modules.length; index++) {
      initialPositions[index] = new SwerveModulePosition();
    }

    Rotation2d heading = readHeading();
    Rotation2d initialHeading;
    if (heading != null) {
      initialHeading = heading;
    } else {
      initialHeading = new Rotation2d();
    }
    odometry = new SwerveDrivePoseEstimator(KINEMATICS, initialHeading, initialPositions, new Pose2d(),
        Constants.VisionConstants.kOdometryStdDevs, Constants.VisionConstants.kMultiTagStdDevs);
    SmartDashboard.putData("Field", field);
    updatePowerAllocation();
  }

  public boolean drive(ChassisSpeeds robotRelativeSpeeds) {
    updatePowerAllocation();
    if (DriverStation.isDisabled() || !isReady()
        || !validGeometry() || !validSpeeds(robotRelativeSpeeds)) {
      stop();
      reportStatus();
      return false;
    }

    commandedSpeeds = new ChassisSpeeds(robotRelativeSpeeds.vxMetersPerSecond,
        robotRelativeSpeeds.vyMetersPerSecond, robotRelativeSpeeds.omegaRadiansPerSecond);
    SwerveModuleState[] targetStates = getWheelStates(robotRelativeSpeeds);
    for (int index = 0; index < modules.length; index++) {
      if (!modules[index].setState(targetStates[index])) {

        stop();
        reportStatus();
        return false;
      }
    }
    return true;
  }

  private static SwerveModuleState[] getWheelStates(ChassisSpeeds speeds) {

    double low = 0.0;
    double high = 1.0;
    double scale = 1.0;
    SwerveModuleState[] best = KINEMATICS.toSwerveModuleStates(new ChassisSpeeds());
    for (int attempt = 0; attempt < 13; attempt++) {
      ChassisSpeeds limitedSpeeds = speeds.times(scale);
      SwerveModuleState[] states = KINEMATICS.toSwerveModuleStates(
          ChassisSpeeds.discretize(limitedSpeeds, Constants.kLoopPeriodSeconds));
      double fastest = 0.0;
      for (SwerveModuleState state : states) {
        fastest = Math.max(fastest, Math.abs(state.speedMetersPerSecond));
      }
      if (fastest <= Constants.SwerveConstants.kMaxSpeedMetersPerSecond) {
        best = states;
        low = scale;
        if (scale == 1.0) {
          break;
        }
      } else {
        high = scale;
      }
      scale = (low + high) / 2.0;
    }
    return best;
  }

  public boolean driveFieldRelative(ChassisSpeeds fieldRelativeSpeeds) {
    Rotation2d heading = readHeading();
    if (heading == null || !validSpeeds(fieldRelativeSpeeds)) {
      stop();
      return false;
    }
    return drive(ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelativeSpeeds, heading));
  }

  public Rotation2d getOperatorRelativeHeading() {
    Rotation2d heading = readHeading();
    if (heading == null) {
      return null;
    } else {
      return heading.minus(operatorPerspective);
    }
  }

  public boolean driveOperatorRelative(ChassisSpeeds speeds) {
    Rotation2d heading = getOperatorRelativeHeading();
    if (heading == null || !validSpeeds(speeds)) {
      stop();
      return false;
    }
    return drive(ChassisSpeeds.fromFieldRelativeSpeeds(speeds, heading));
  }

  public boolean pointWheelsAt(Rotation2d direction) {
    return pointWheels(new Rotation2d[] {direction, direction, direction, direction});
  }

  public boolean brake() {
    double angle = Math.atan2(Constants.trackWidth, Constants.wheelBase);
    return pointWheels(new Rotation2d[] {
        Rotation2d.fromRadians(angle), Rotation2d.fromRadians(-angle),
        Rotation2d.fromRadians(-angle), Rotation2d.fromRadians(angle)});
  }

  private boolean pointWheels(Rotation2d[] angles) {
    commandedSpeeds = new ChassisSpeeds();
    if (DriverStation.isDisabled() || !isReady()) {
      stop();
      return false;
    }
    for (int i = 0; i < modules.length; i++) {
      if (!modules[i].pointAt(angles[i])) {
        stop();
        return false;
      }
    }
    return true;
  }

  public void addVisionMeasurement(Pose2d pose, double timestampSeconds) {
    addVisionMeasurement(pose, timestampSeconds, Constants.VisionConstants.kMultiTagStdDevs);
  }

  public void addVisionMeasurement(Pose2d pose, double timestampSeconds, Matrix<N3, N1> stdDevs) {
    double now = Timer.getFPGATimestamp();
    if (!odometryInitialized || pose == null || stdDevs == null || timestampSeconds < odometryStarted
        || !Double.isFinite(timestampSeconds) || timestampSeconds > now
        || now - timestampSeconds > Constants.VisionConstants.MAX_FRAME_AGE
        || !Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getRotation().getRadians())) {
      return;
    }
    for (int i = 0; i < 3; i++) {
      if (!Double.isFinite(stdDevs.get(i, 0)) || stdDevs.get(i, 0) <= 0) {
        return;
      }
    }

    if (!Double.isFinite(lastFieldFix)) {
      var historical = odometry.sampleAt(timestampSeconds);
      Rotation2d heading = readHeading();
      if (historical.isEmpty() || heading == null) {
        return;
      }
      SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
      for (int i = 0; i < modules.length; i++) {
        positions[i] = modules[i].getPosition();
        if (positions[i] == null) {
          return;
        }
      }
      Pose2d current = pose.transformBy(new edu.wpi.first.math.geometry.Transform2d(
          historical.get(), getPose()));
      odometry.resetPosition(heading, positions, current);
      odometry.updateWithTime(now, heading, positions);
      odometryStarted = now;
    } else {
      odometry.addVisionMeasurement(pose, timestampSeconds, stdDevs);
    }
    lastFieldFix = now;
    field.getObject("VisionPose").setPose(pose);
  }

  public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
    if (odometryInitialized) {
      return odometry.sampleAt(timestampSeconds);
    } else {
      return Optional.empty();
    }
  }

  public Command sysId(boolean steer, boolean dynamic, SysIdRoutine.Direction direction) {
    String name;
    if (steer) {
      name = "SwerveSteer";
    } else {
      name = "SwerveTranslation";
    }
    SysIdRoutineLog stateLog = new SysIdRoutineLog(name);
    double limit;
    if (steer) {
      limit = Constants.SwerveConstants.kMaxTurnVolts;
    } else {
      limit = Constants.SwerveConstants.kMaxDriveVolts;
    }
    SysIdRoutine routine = new SysIdRoutine(
        new SysIdRoutine.Config(Volts.of(1).per(Second), Volts.of(Math.min(2.0, limit)),
            Seconds.of(Math.min(10.0, limit)), state -> {
              stateLog.recordState(state);
              SignalLogger.writeString(name + "_State", state.toString());
            }),
        new SysIdRoutine.Mechanism(voltage -> {
          characterize(steer, voltage.in(Volts));
        },
            log -> {
              for (SwerveModule module : modules) {
                module.logCharacterization(log, steer);
              }
            }, this, name));
    Command align;
    if (steer) {
      align = Commands.none();
    } else {
      align = run(() -> {
        if (!pointWheelsAt(Rotation2d.kZero)) {
          characterizationFailed = true;
        }
      }).until(() -> {
        return allWheelsForward();
      }).withTimeout(3.0);
    }
    Command characterization;
    if (dynamic) {
      characterization = routine.dynamic(direction);
    } else {
      characterization = routine.quasistatic(direction);
    }
    return runOnce(() -> {
      stop();
      characterizationFailed = false;
    }).andThen(align, characterization
        .onlyIf(() -> {
          return !characterizationFailed && (steer || allWheelsForward());
        }))
        .until(() -> {
          return characterizationFailed || !DriverStation.isTestEnabled() || !isReady();
        })
        .finallyDo(() -> {
          this.stop();
        })
        .onlyIf(() -> {
          return DriverStation.isTestEnabled() && isStopped();
        });
  }

  private boolean allWheelsForward() {
    for (SwerveModule module : modules) {
      if (!module.isPointedForward()) {
        return false;
      }
    }
    return true;
  }

  private void characterize(boolean steer, double volts) {
    if (characterizationFailed || !DriverStation.isTestEnabled() || !isReady()
        || (!steer && !allWheelsForward())) {
      characterizationFailed = true;
      stop();
      return;
    }
    for (SwerveModule module : modules) {
      if (!module.characterize(steer, volts)) {
        characterizationFailed = true;
        stop();
        return;
      }
    }
  }

  private void publishTelemetry() {
    boolean valid = odometryInitialized && isReady();
    SmartDashboard.putBoolean("DriveState/Valid", valid);
    if (!valid) {
      lastTelemetryTimestamp = 0.0;
      return;
    }
    SwerveModuleState[] states = new SwerveModuleState[modules.length];
    SwerveModuleState[] targets = new SwerveModuleState[modules.length];
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      states[i] = modules[i].getState();
      targets[i] = modules[i].getTargetState();
      positions[i] = modules[i].getPosition();
      if (states[i] == null || positions[i] == null) {
        SmartDashboard.putBoolean("DriveState/Valid", false);
        lastTelemetryTimestamp = 0.0;
        return;
      }
    }
    double now = Timer.getFPGATimestamp();
    double elapsedSeconds;
    if (lastTelemetryTimestamp == 0.0) {
      elapsedSeconds = 0.0;
    } else {
      elapsedSeconds = now - lastTelemetryTimestamp;
    }
    telemetry.telemeterize(getPose(), KINEMATICS.toChassisSpeeds(states), states, targets,
        positions, now, elapsedSeconds);
    lastTelemetryTimestamp = now;
  }

  private Rotation2d readHeading() {
    Rotation2d rawHeading = readRawHeading();
    if (headingResetRequired || rawHeading == null) {
      return null;
    }
    return rawHeading.minus(headingOffset);
  }

  private Rotation2d readRawHeading() {
    if (gyro.hasResetOccurred()) {
      headingResetRequired = true;
      odometryInitialized = false;
      DriverStation.reportWarning(
          "Pigeon restarted: stop and reset heading before using field-relative drive.", false);
    }
    var yaw = gyro.getYaw();
    double yawDegrees = yaw.getValueAsDouble();
    if (!yaw.getStatus().isOK()
        || !(yaw.getTimestamp().getLatency() <= Constants.SwerveConstants.kMaxSensorAgeSeconds)
        || !Double.isFinite(yawDegrees)) {
      return null;
    }
    return Rotation2d.fromDegrees(yawDegrees);
  }

  public boolean hasHeading() {
    return readHeading() != null;
  }

  public void resetHeading() {
    if (!isStopped()) {
      DriverStation.reportWarning("Stop before resetting heading.", false);
      return;
    }
    Rotation2d heading = readRawHeading();
    if (heading == null) {
      DriverStation.reportWarning("Heading reset ignored: gyro reading unavailable.", false);
      return;
    }
    headingOffset = heading.minus(operatorPerspective);
    headingResetRequired = false;
    headingResetPending = true;
    odometryInitialized = false;
    lastFieldFix = Double.NEGATIVE_INFINITY;
  }

  public boolean resetFieldPose(Pose2d pose) {
    if (pose == null || !Double.isFinite(pose.getX()) || !Double.isFinite(pose.getY())
        || !Double.isFinite(pose.getRotation().getRadians()) || !isStopped()) {
      return false;
    }
    Rotation2d heading = readHeading();
    if (heading == null) {
      return false;
    }
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
    for (int i = 0; i < modules.length; i++) {
      positions[i] = modules[i].getPosition();
      if (positions[i] == null) {
        return false;
      }
    }
    odometry.resetPosition(heading, positions, pose);
    double now = Timer.getFPGATimestamp();
    odometry.updateWithTime(now, heading, positions);
    odometryStarted = now;
    lastFieldFix = now;
    odometryInitialized = true;
    headingResetPending = false;
    return true;
  }

  // Require zero demand and stopped wheels
  public boolean isStopped() {
    if (!isReady() || commandedSpeeds.vxMetersPerSecond != 0.0
        || commandedSpeeds.vyMetersPerSecond != 0.0
        || commandedSpeeds.omegaRadiansPerSecond != 0.0) {
      return false;
    }
    for (SwerveModule module : modules) {
      double speed = module.getSpeed();
      if (!Double.isFinite(speed)
          || Math.abs(speed) > Constants.SwerveConstants.kStoppedSpeedMetersPerSecond) {
        return false;
      }
    }
    return true;
  }

  public Pose2d getPose() {
    return odometry.getEstimatedPosition();
  }

  public boolean isReady() {
    if (!hardwareEnabled) {
      return false;
    }
    for (SwerveModule module : modules) {
      if (!module.isReady()) {
        return false;
      }
    }
    return true;
  }

  private void reportStatus() {
    boolean modulesReady = isReady();
    if (modulesReady == previousModulesReady) {
      return;
    }
    if (modulesReady) {
      DriverStation.reportWarning("Swerve module health restored.", false);
    } else {
      DriverStation.reportError("Swerve outputs disabled: one or more modules have an invalid sensor or motor configuration status.", false);
    }
    previousModulesReady = modulesReady;
  }

  public void stop() {
    commandedSpeeds = new ChassisSpeeds();
    for (SwerveModule module : modules) {
      module.stop();
    }
  }

  private boolean validGeometry() {
    return isPositiveFinite(Constants.SwerveConstants.kWheelBaseMeters)
        && isPositiveFinite(Constants.SwerveConstants.kTrackWidthMeters)
        && isPositiveFinite(Constants.kLoopPeriodSeconds)
        && isPositiveFinite(Constants.SwerveConstants.kMaxSpeedMetersPerSecond);
  }

  private static boolean validSpeeds(ChassisSpeeds speeds) {
    return speeds != null
        && Double.isFinite(speeds.vxMetersPerSecond)
        && Double.isFinite(speeds.vyMetersPerSecond)
        && Double.isFinite(speeds.omegaRadiansPerSecond);
  }

  private static boolean isPositiveFinite(double value) {
    return value > 0.0 && Double.isFinite(value);
  }

  @Override
  public void periodic() {
    for (SwerveModule module : modules) {
      module.periodic();
    }
    updatePowerAllocation();
    if (DriverStation.isDisabled() || !isReady()) {
      stop();
    }
    updateOdometry();
    reportStatus();
    updateDashboard();
    publishTelemetry();
    if (!operatorPerspectiveApplied || DriverStation.isDisabled()) {
      DriverStation.getAlliance().ifPresent(alliance -> {
        if (alliance == DriverStation.Alliance.Red) {
          operatorPerspective = Rotation2d.k180deg;
        } else {
          operatorPerspective = Rotation2d.kZero;
        }
        operatorPerspectiveApplied = true;
      });
    }
  }

  private void updateOdometry() {
    Rotation2d heading = readHeading();
    if (heading == null || !isReady()) {
      odometryInitialized = false;
      return;
    }
    SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
    for (int index = 0; index < modules.length; index++) {
      positions[index] = modules[index].getPosition();
      if (positions[index] == null) {
        odometryInitialized = false;
        return;
      }
    }

    if (!odometryInitialized) {
      Pose2d pose = odometry.getEstimatedPosition();
      if (headingResetPending) {
        pose = new Pose2d(pose.getTranslation(), operatorPerspective);
        headingResetPending = false;
      }
      lastFieldFix = Double.NEGATIVE_INFINITY;
      odometryStarted = Timer.getFPGATimestamp();
      odometry.resetPosition(heading, positions, pose);
      odometryInitialized = true;
    } else {
      odometry.updateWithTime(Timer.getFPGATimestamp(), heading, positions);
    }
  }

  private void updateDashboard() {
    field.setRobotPose(getPose());
    SmartDashboard.putBoolean("Navigation/Localized", hasFieldPose());
    telemetryCycleCount++;
    if (telemetryCycleCount % 5 != 0) {
      return;
    }
    SmartDashboard.putNumber("Power/ExternalLoadDemand", activeExternalLoad);
    SmartDashboard.putNumber("Power/SwervePowerScale", activeSwervePowerScale);
    SmartDashboard.putNumber("Power/AccelerationSlewScale", activeAccelerationSlewScale);
    SmartDashboard.putNumber("Power/VoltageSlewScale", activeVoltageSlewScale);
    SmartDashboard.putNumber("Power/ActiveDriveSupplyLimitAmps", activeDriveSupplyLimitAmps);
    SmartDashboard.putNumber("Swerve/CommandedVxMetersPerSecond", commandedSpeeds.vxMetersPerSecond);
    SmartDashboard.putNumber("Swerve/CommandedVyMetersPerSecond", commandedSpeeds.vyMetersPerSecond);
    SmartDashboard.putNumber("Swerve/CommandedOmegaRadiansPerSecond", commandedSpeeds.omegaRadiansPerSecond);
    SmartDashboard.putNumber("Swerve/BatteryVoltage", RobotController.getBatteryVoltage());
    SmartDashboard.putBoolean("Swerve/BrownedOut", RobotController.isBrownedOut());
    var can = RobotController.getCANStatus();
    SmartDashboard.putNumber("Swerve/CANUtilization", can.percentBusUtilization);
    SmartDashboard.putNumber("Swerve/CANBusOffCount", can.busOffCount);
    SmartDashboard.putNumber("Swerve/CANTxFullCount", can.txFullCount);
    SmartDashboard.putNumber("Swerve/CANReceiveErrorCount", can.receiveErrorCount);
    SmartDashboard.putNumber("Swerve/CANTransmitErrorCount", can.transmitErrorCount);
    SmartDashboard.putBoolean("Swerve/HardwareEnabled", hardwareEnabled);
    Rotation2d fieldHeading = readHeading();
    SmartDashboard.putBoolean("Swerve/PigeonConnected", fieldHeading != null);
    double fieldHeadingDegrees;
    if (fieldHeading != null) {
      fieldHeadingDegrees = fieldHeading.getDegrees();
    } else {
      fieldHeadingDegrees = Double.NaN;
    }
    SmartDashboard.putNumber("Swerve/FieldHeadingDegrees", fieldHeadingDegrees);
    SmartDashboard.putBoolean("Swerve/HeadingResetRequired", headingResetRequired);
    SmartDashboard.putBoolean("Swerve/OdometryUpdating", odometryInitialized);
    SmartDashboard.putBoolean("Swerve/ModulesReady", isReady());
    SmartDashboard.putNumber("Swerve/PoseXMeters", getPose().getX());
    SmartDashboard.putNumber("Swerve/PoseYMeters", getPose().getY());
    SmartDashboard.putNumber("Swerve/PoseHeadingDegrees", getPose().getRotation().getDegrees());
    for (SwerveModule module : modules) {
      module.updateDashboard();
    }
  }
}