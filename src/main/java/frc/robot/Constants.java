package frc.robot;

import com.ctre.phoenix6.CANBus;

import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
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

  // Control loop period in seconds 
  public static final double kLoopPeriodSeconds = 0.02;

  // Steering axis spacing left to right, in meters.
  public static final double trackWidth = 0.550;

  // Steering-axis spacing front to rear, in meters.
  public static final double wheelBase = 0.555;

  // Module order: front left, front right, rear left, rear right.
  public static final SwerveDriveKinematics swerveKinematics =
      new SwerveDriveKinematics(
          new Translation2d(wheelBase / 2.0, trackWidth / 2.0),
          new Translation2d(wheelBase / 2.0, -trackWidth / 2.0),
          new Translation2d(-wheelBase / 2.0, trackWidth / 2.0),
          new Translation2d(-wheelBase / 2.0, -trackWidth / 2.0));

  // Check offsets again after changing encoder direction.
  // Front left CAN IDs and directions.
  public static final int frontLeftDriveMotorId = 1;

  public static final int frontLeftSteerMotorId = 2;

  public static final int frontLeftEncoderId = 1;

  public static final boolean frontLeftDriveInverted = false;

  public static final boolean frontLeftSteerInverted = true;

  public static final boolean frontLeftEncoderInverted = false;

  // Forward encoder reading in rotations, after direction correction.
  public static final double frontLeftEncoderOffsetRotations = -0.284180;

  // Front right CAN IDs and directions
  public static final int frontRightDriveMotorId = 3;

  public static final int frontRightSteerMotorId = 4;

  public static final int frontRightEncoderId = 3;

  public static final boolean frontRightDriveInverted = true;

  public static final boolean frontRightSteerInverted = true;

  public static final boolean frontRightEncoderInverted = false;

  // Forward encoder reading in rotations, after direction correction.
  public static final double frontRightEncoderOffsetRotations = 0.364990;

  // Rear right CAN IDs and directions.
  public static final int rearRightDriveMotorId = 5;

  public static final int rearRightSteerMotorId = 6;

  public static final int rearRightEncoderId = 5;

  public static final boolean rearRightDriveInverted = true;

  public static final boolean rearRightSteerInverted = true;

  public static final boolean rearRightEncoderInverted = false;

  // Forward encoder reading in rotations, after direction correction.
  public static final double rearRightEncoderOffsetRotations = -0.289307;

  // Rear left CAN IDs and directions.
  public static final int rearLeftDriveMotorId = 7;

  public static final int rearLeftSteerMotorId = 8;

  public static final int rearLeftEncoderId = 7;

  public static final boolean rearLeftDriveInverted = false;

  public static final boolean rearLeftSteerInverted = true;

  public static final boolean rearLeftEncoderInverted = false;

  // Forward encoder reading in rotations, after direction correction.
  public static final double rearLeftEncoderOffsetRotations = 0.226318;

  // Driver input settings.
  public static final class OperatorConstants {

    public static final int kDriverControllerPort = 0;

    // Shared by drive shaping and enable neutral detection, allowing small resting offsets.
    // Translation uses stick magnitude; rotation uses one axis.
    public static final double kDeadband = 0.06;

    // Stick speed multipliers.
    public static final double kForwardSpeedScale = 1.0;

    public static final double kStrafeSpeedScale = 1.0;

    public static final double kRotationSpeedScale = 1.0;

    // Normalized input change per second: about 0.33 s from rest to full demand.
    // Translation and rotation share this budget when commanded together.
    public static final double kTranslationSlewRatePerSecond = 3.20;
    public static final double kRotationSlewRatePerSecond = 3.20;

    // Same-direction slowdowns and release brake in about 0.20 s from full demand.
    public static final double kTranslationReleaseSlewRatePerSecond = 5.0;
    public static final double kRotationReleaseSlewRatePerSecond = 5.0;

    // Caps elapsed time to prevent input jumps after a delay.
    public static final double kMaxLimiterStepSeconds = 0.04;

    // No instances needed.
    private OperatorConstants() {}
  }

  
  public static final class SwerveConstants {

    public static final CANBus kCanBus = CANBus.roboRIO();

    public static final int kPigeonCanId = 0;

    public static final double kWheelBaseMeters = wheelBase;

    public static final double kTrackWidthMeters = trackWidth;

    // Verify wheel diameter and gearing on the robot.
    public static final double kWheelDiameterMeters = 0.1016; // 4 inch diameter may need to be tuned out

    // Motor rotations per wheel rotation
    public static final double kDriveReduction = 6.75;

    public static final double kMaxSpeedMetersPerSecond = 2.25; // last working version at 2.0 (this val based on gear ratio)

    // Start threshold to avoid steering at near zero speed (mucho slow)
    public static final double kMinimumModuleSpeedMetersPerSecond = 0.03;

    // Lower stop threshold prevents start/stop jitterin
    public static final double kModuleStopSpeedMetersPerSecond = 0.015;

    // Rotation cap based on wheel speed and chassis
    public static final double kMaxAngularSpeedRadPerSec = Math.min(
        Math.PI * 2.0,
        kMaxSpeedMetersPerSecond / Math.hypot(kWheelBaseMeters / 2.0, kTrackWidthMeters / 2.0));

    public static final double kMaxDriveVolts = 12.0; // last working version at 3.0 (this val was at 25% power)

    // Feedforward volts per m/s; requires tuning
    public static final double kDriveKV = 2.0;

    // Drive feedforward: V and V/(m/s²). Zero until measured with SysId.
    public static final double kDriveKS = 0.0;
    public static final double kDriveKA = 0.0;

    // Bounds voltage steps from feedback and changing wheel alignment. A starting
    // point for floor testing; emergency/disabled stops still go directly to zero.
    // Software limit in V/s for both rising and falling drive voltage commands.
    // Higher positive values respond faster; 0 disables this software ramp.
    public static final double kDriveVoltageSlewRateVoltsPerSecond = 148.0; // og at 24

    // Maximum elapsed time credited to one voltage ramp update; must be below watchdog expiry.
    public static final double kDriveVoltageMaxStepSeconds = 0.04;

    // Talon voltage ramp periods (seconds from 0 to 12 V). Leave zero when using
    // the software ramp. VoltageOut uses OPEN-loop ramps, even with software PID;
    // closed-loop ramps apply only to onboard closed-loop control requests.
    public static final double kDriveOpenLoopRampSeconds = 0.0;
    public static final double kDriveClosedLoopRampSeconds = 0.0;
    public static final double kTurnOpenLoopRampSeconds = 0.0;
    public static final double kTurnClosedLoopRampSeconds = 0.0;

    // Speed correction volts per m/s.
    public static final double kDriveP = 2.25; // last working version at 2.0; tune these on blocks and make driving setup faster

    public static final double kMaxDriveCorrectionVolts = 3; //og 2.75

    // Stationary threshold for heading resets and characterization.
    public static final double kStoppedSpeedMetersPerSecond = 0.05;

    // Stop if required drive feedback is unavailable.
    public static final boolean kEnableDriveVelocityCorrection = true;

    // Steering PID gains; angles use radians.
    public static final double kTurnP = 1.25; // keep this value


    public static final double kTurnI = 0.0;

    public static final double kTurnD = 0.0;

    // Velocity damping in volts per rad/s.
    public static final double kTurnVelocityDamping = 0.15;

    // Below this rate, steering can stop within tolerance.
    public static final double kTurnSettledVelocityRadPerSec = 0.1;

    // Buffer around 90 degrees before reversing wheel direction.
    public static final double kTurnOptimizationHysteresisRad = Math.toRadians(5.0);

    // Steering tolerance in degrees, not percent or encoder resolution. //ONE OF THE THINGS DONE 
    public static final double kTurnToleranceDegrees = 2.7;

    public static final double kTurnToleranceRad = Math.toRadians(kTurnToleranceDegrees);

    // Encoder rounding, separate from steering tolerance. // also glad this is here (from docs)
    public static final double kCancoderCountsPerRotation = 4096.0;

    // Critical sensor update rate.
    public static final double kSensorUpdateFrequencyHz = 100.0;

    // Reject older sensor feedback.
    public static final double kMaxSensorAgeSeconds = 0.1;

    // missed loop end cutoff
    public static final double kMotorSafetyExpirationSeconds = 0.1;

    // Extra error allowed before steering restarts.
    public static final double kTurnToleranceHysteresisRad = Math.toRadians(1.0);

    // Steering profile speed and acceleration limits.
    public static final double kMaxTurnRadPerSec = Math.PI * 2.0;

    public static final double kMaxTurnAccelRadPerSecSquared = Math.PI * 4.0;

    public static final double kMaxTurnVolts = 1024.0; // can be increased nicely og at 24
    // Supply limits battery current; stator limits motor torque. // no brownies
    public static final double kDriveSupplyLimitAmps = 1040.0; // last working version at 40

    public static final double kDriveStatorLimitAmps = 1060.0; // last working version at 60

    public static final double kTurnSupplyLimitAmps = 1025.0; // last working version at 25.0

    public static final double kTurnStatorLimitAmps = 1040.0; // last working version at 25.0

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

    // Nun needed
    private SwerveConstants() {}
  }

  // Settings for one module.
  public record ModuleConfiguration(
      int driveCanId, int turnCanId, int encoderCanId, double encoderOffsetRotations,
      boolean driveInverted, boolean turnInverted, boolean encoderInverted) {
    // Checks ID ranges; Swerve checks duplicates.
    public boolean hasValidIds() {
      return isValidCanId(driveCanId) && isValidCanId(turnCanId) && isValidCanId(encoderCanId);
    }

    // Valid CAN IDs are 0 through 62.
    private static boolean isValidCanId(int canId) {
      return canId >= 0 && canId <= 62;
    }
  }
  public static final class VisionConstants {
    public static final double TRANSLATION_KP = 1.8;
    public static final double ROTATION_KP = 2.5;

    public static final double MAX_LINEAR_SPEED = 0.75;
    public static final double MAX_ANGULAR_SPEED = 1.2;

    public static final double MIN_LINEAR_SPEED = 0.18;
    public static final double MIN_ANGULAR_SPEED = 0.30;

    public static final double POSITION_TOLERANCE = 0.05;
    public static final double ANGLE_TOLERANCE =
        Math.toRadians(3.0);

    public static final double MAX_FRAME_AGE = 0.35;
    public static final double MAX_TARGET_RANGE = 4.0;
    public static final String kFrontCameraName = "FrontCamera";
    public static final String kBackCameraName = "BackCamera";

    // Robot-to-camera transforms (X forward, Y left, Z up in meters)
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

    // Single-tag ambiguity rejection threshold (lower is more reliable)
    public static final double kMaxSingleTagAmbiguity = 0.20;

    // Base standard deviations for pose estimation [x (m), y (m), theta (rad)]
    public static final Matrix<N3, N1> kSingleTagStdDevs = VecBuilder.fill(4.0, 4.0, 8.0);
    public static final Matrix<N3, N1> kMultiTagStdDevs = VecBuilder.fill(0.5, 0.5, 1.0);

    // Alignment offsets (robot center relative to tag, or camera relative to tag)
    public static final double kAlignTargetXDistanceMeters = 1.0; // Desired distance in front of tag
    public static final double kAlignLateralOffsetRightMeters = 0.18;
    public static final double kAlignLateralOffsetLeftMeters = -0.20;

    private VisionConstants() {}
  }

  // No instances needed.
  private Constants() {}
}
