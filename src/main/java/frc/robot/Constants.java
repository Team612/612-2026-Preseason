package frc.robot;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.math.util.Units;

public final class Constants {

  // Loop period seconds
  public static final double kLoopPeriodSeconds = 0.02;

  // Track width meters
  public static final double trackWidth = 0.550;

  // Wheelbase meters
  public static final double wheelBase = 0.555;

  // Module order FL FR RL RR
  public static final SwerveDriveKinematics swerveKinematics =
      new SwerveDriveKinematics(
          new Translation2d(wheelBase / 2.0, trackWidth / 2.0),
          new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
          new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),
          new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0));

  public static final int frontLeftDriveMotorId = 1;

  public static final int frontLeftSteerMotorId = 2;

  public static final int frontLeftEncoderId = 1;

  public static final boolean frontLeftDriveInverted = false;

  public static final boolean frontLeftSteerInverted = true;

  public static final boolean frontLeftEncoderInverted = false;

  public static final double frontLeftEncoderOffsetRotations = -0.284180;

  public static final int frontRightDriveMotorId = 3;

  public static final int frontRightSteerMotorId = 4;

  public static final int frontRightEncoderId = 3;

  public static final boolean frontRightDriveInverted = true;

  public static final boolean frontRightSteerInverted = true;

  public static final boolean frontRightEncoderInverted = false;

  public static final double frontRightEncoderOffsetRotations = 0.364990;

  public static final int rearRightDriveMotorId = 5;

  public static final int rearRightSteerMotorId = 6;

  public static final int rearRightEncoderId = 5;

  public static final boolean rearRightDriveInverted = true;

  public static final boolean rearRightSteerInverted = true;

  public static final boolean rearRightEncoderInverted = false;

  public static final double rearRightEncoderOffsetRotations = -0.289307;

  public static final int rearLeftDriveMotorId = 7;

  public static final int rearLeftSteerMotorId = 8;

  public static final int rearLeftEncoderId = 7;

  public static final boolean rearLeftDriveInverted = false;

  public static final boolean rearLeftSteerInverted = true;

  public static final boolean rearLeftEncoderInverted = false;

  public static final double rearLeftEncoderOffsetRotations = 0.226318;

  public static final class OperatorConstants {

    public static final int kDriverControllerPort = 0;

    public static final double kDeadband = 0.06;

    public static final double kForwardSpeedScale = 1.0;

    public static final double kStrafeSpeedScale = 1.0;

    public static final double kRotationSpeedScale = 1.0;

    // Relaxed slew rate limits
    public static final double kTranslationSlewRatePerSecond = 8.0; // Old: 3.20
    public static final double kRotationSlewRatePerSecond = 8.0; // Old: 3.20

    public static final double kTranslationReleaseSlewRatePerSecond = 12.0; // Old: 5.0
    public static final double kRotationReleaseSlewRatePerSecond = 12.0; // Old: 5.0

    public static final double kMaxLimiterStepSeconds = 0.08; // Old: 0.04

    private OperatorConstants() {
    }
  }

  public static final class PowerManagementConstants {

    // Minimum fraction of normal swerve rate/current budget preserved under heavy other loads
    public static final double kMinSwervePowerScale = 0.25;

    // Minimum fraction of normal drive supply current limit allowed when throttled
    public static final double kMinDriveSupplyCurrentScale = 0.45;

    // Minimum fraction of normal acceleration slew rate allowed when throttled
    public static final double kMinAccelerationSlewScale = 0.25;

    // Minimum fraction of normal voltage slew rate allowed when throttled
    public static final double kMinVoltageSlewScale = 0.30;

    // Battery voltage thresholds for proactive sag/brownout protection
    public static final double kNominalBatteryVolts = 12.6;
    public static final double kLowBatteryThresholdVolts = 10.8;
    public static final double kCriticalBatteryVolts = 9.5;

    // Minimum delta in supply current limit before re-applying TalonFX config
    public static final double kCurrentLimitUpdateThresholdAmps = 2.0;

    private PowerManagementConstants() {
    }
  }

  public static final class SwerveConstants {

    public static final CANBus kCanBus = CANBus.roboRIO();

    public static final int kPigeonCanId = 0;

    public static final double kWheelBaseMeters = wheelBase;

    public static final double kTrackWidthMeters = trackWidth;

    public static final double kWheelDiameterMeters = 0.1016;

    // Motor rotations per wheel rotation
    public static final double kDriveReduction = 6.75;

    public static final double kMaxSpeedMetersPerSecond = 2.25;

    public static final double kMinimumModuleSpeedMetersPerSecond = 0.03;

    public static final double kModuleStopSpeedMetersPerSecond = 0.015;

    public static final double kMaxAngularSpeedRadPerSec = Math.min(
        Math.PI * 2.0,
        kMaxSpeedMetersPerSecond / Math.hypot(kWheelBaseMeters / 2.0, kTrackWidthMeters / 2.0));

    // Relaxed voltage and slew limits
    public static final double kMaxDriveVolts = 12.6; // Old: 12.0

    // Feedforward V meters per second tune experimentally
    public static final double kDriveKV = 2.0;

    // Feedforward V V meters per second² measure with SysId
    public static final double kDriveKS = 0.0;
    public static final double kDriveKA = 0.0;

    public static final double kDriveVoltageSlewRateVoltsPerSecond = 60.0; // Old: 24.0

    public static final double kDriveVoltageMaxStepSeconds = 0.08; // Old: 0.04

    public static final double kDriveOpenLoopRampSeconds = 0.0; // Old: 0.0
    public static final double kDriveClosedLoopRampSeconds = 0.0; // Old: 0.0
    public static final double kTurnOpenLoopRampSeconds = 0.0; // Old: 0.0
    public static final double kTurnClosedLoopRampSeconds = 0.0; // Old: 0.0

    // Speed correction V meters per second
    public static final double kDriveP = 2.0;

    public static final double kMaxDriveCorrectionVolts = 4.5; // Old: 2.75

    public static final double kStoppedSpeedMetersPerSecond = 0.05;

    public static final boolean kEnableDriveVelocityCorrection = true;

    // Steering PID uses radians
    public static final double kTurnP = 5.25;

    public static final double kTurnI = 0.0;

    public static final double kTurnD = 0.0;

    // Damping V radians per second
    public static final double kTurnVelocityDamping = 0.15;

    public static final double kTurnSettledVelocityRadPerSec = 0.1;

    // Reversal hysteresis around 90
    public static final double kTurnOptimizationHysteresisRad = Math.toRadians(5.0);

    public static final double kTurnToleranceDegrees = 2.7;

    public static final double kTurnToleranceRad = Math.toRadians(kTurnToleranceDegrees);

    public static final double kCancoderCountsPerRotation = 4096.0;

    public static final double kSensorUpdateFrequencyHz = 100.0;

    public static final double kMaxSensorAgeSeconds = 0.1;

    public static final double kMotorSafetyExpirationSeconds = 0.1;

    public static final double kTurnToleranceHysteresisRad = Math.toRadians(1.0);

    public static final double kMaxTurnRadPerSec = Math.PI * 2.0;

    public static final double kMaxTurnAccelRadPerSecSquared = Math.PI * 4.0;

    public static final double kMaxTurnVolts = 12.6; // Old: 12.0

    public static final double kDriveSupplyLimitAmps = 50.0; // Old: 40.0

    public static final double kDriveStatorLimitAmps = 75.0; // Old: 60.0

    public static final double kTurnSupplyLimitAmps = 30.0; // Old: 25.0

    public static final double kTurnStatorLimitAmps = 45.0; // Old: 40.0

    public static final ModuleConfiguration kFrontLeft =
        new ModuleConfiguration(
            frontLeftDriveMotorId, frontLeftSteerMotorId, frontLeftEncoderId,
            frontLeftEncoderOffsetRotations,
            frontLeftDriveInverted, frontLeftSteerInverted, frontLeftEncoderInverted);

    public static final ModuleConfiguration kFrontRight =
        new ModuleConfiguration(
            frontRightDriveMotorId, frontRightSteerMotorId, frontRightEncoderId,
            frontRightEncoderOffsetRotations,
            frontRightDriveInverted, frontRightSteerInverted, frontRightEncoderInverted);

    public static final ModuleConfiguration kRearLeft =
        new ModuleConfiguration(
            rearLeftDriveMotorId, rearLeftSteerMotorId, rearLeftEncoderId,
            rearLeftEncoderOffsetRotations,
            rearLeftDriveInverted, rearLeftSteerInverted, rearLeftEncoderInverted);

    public static final ModuleConfiguration kRearRight =
        new ModuleConfiguration(
            rearRightDriveMotorId, rearRightSteerMotorId, rearRightEncoderId,
            rearRightEncoderOffsetRotations,
            rearRightDriveInverted, rearRightSteerInverted, rearRightEncoderInverted);

    private SwerveConstants() {
    }
  }

  public record ModuleConfiguration(
      int driveCanId, int turnCanId, int encoderCanId, double encoderOffsetRotations,
      boolean driveInverted, boolean turnInverted, boolean encoderInverted) {

    public boolean hasValidIds() {
      return isValidCanId(driveCanId) && isValidCanId(turnCanId) && isValidCanId(encoderCanId);
    }

    // CAN IDs 0 62
    private static boolean isValidCanId(int canId) {
      return canId >= 0 && canId <= 62;
    }
  }

  public static final class VisionConstants {

    public static final Matrix<N3, N1> kOdometryStdDevs = VecBuilder.fill(0.30, 0.30, 0.10);
    public static final double kNavigationTimeoutSeconds = 30.0;
    public static final double kFieldPoseMaxAgeSeconds = 15.0;
    public static final double kMaxPoseHeightMeters = 0.50;
    public static final double TRANSLATION_KP = 1.8;
    public static final double ROTATION_KP = 2.5;

    public static final double MAX_LINEAR_SPEED = 0.75;
    public static final double MAX_ANGULAR_SPEED = 1.2;

    public static final double MIN_LINEAR_SPEED = 0.18;
    public static final double MIN_ANGULAR_SPEED = 0.30;

    public static final double POSITION_TOLERANCE = 0.05;
    public static final double POSITION_SETTLE_MARGIN = 0.02;
    public static final double ANGLE_SETTLE_MARGIN = Math.toRadians(1.0);
    public static final double SETTLE_TIME_SECONDS = 0.25;
    public static final double ANGLE_TOLERANCE =
        Math.toRadians(3.0);

    public static final double MAX_FRAME_AGE = 0.35;
    public static final double MAX_TARGET_RANGE = 4.0;
    public static final String kFrontCameraName = "FrontCamera";
    public static final String kBackCameraName = "BackCamera";

    public static final Transform3d kRobotToFrontCam =
        new Transform3d(
            new Translation3d(
                Units.inchesToMeters(7.5),
                Units.inchesToMeters(0.0),
                Units.inchesToMeters(8.0)),
            new Rotation3d(0.0, 0.0, 0.0));

    public static final Transform3d kRobotToBackCam =
        new Transform3d(
            new Translation3d(
                Units.inchesToMeters(-15.0),
                Units.inchesToMeters(-12.0),
                Units.inchesToMeters(36.0)),
            new Rotation3d(0.0, Units.degreesToRadians(17.0), Units.degreesToRadians(180.0)));

    public static final double kMaxSingleTagAmbiguity = 0.20;

    public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(0.20, 0.20, 0.50);
    public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.08, 0.08, 0.15);

    public static final double kAlignTargetXDistanceMeters = 1.0;
    public static final double kAlignLateralOffsetRightMeters = 0.18;
    public static final double kAlignLateralOffsetLeftMeters = -0.20;

    private VisionConstants() {
    }
  }

  private Constants() {
  }
}
