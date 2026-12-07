package frc.robot.subsystems;

import edu.wpi.first.math.MathUtil;
import java.util.function.DoubleSupplier;

final class DriveVoltageLimiter {
  private final double baseRate;
  private final double maxStepSeconds;
  private final double expirationSeconds;
  private final DoubleSupplier clock;
  private double rateScale = 1.0;
  private double voltage;
  private double timestamp;

  DriveVoltageLimiter(double rate, double maxStepSeconds, double expirationSeconds,
      DoubleSupplier clock) {
    if (!Double.isFinite(rate) || rate < 0.0
        || !Double.isFinite(maxStepSeconds) || maxStepSeconds <= 0.0
        || !Double.isFinite(expirationSeconds) || expirationSeconds <= maxStepSeconds) {
      throw new IllegalArgumentException("Invalid drive voltage slew rate or timing limits");
    }
    this.baseRate = rate;
    this.maxStepSeconds = maxStepSeconds;
    this.expirationSeconds = expirationSeconds;
    this.clock = java.util.Objects.requireNonNull(clock);
    reset();
  }

  void setRateScale(double scale) {
    if (!Double.isFinite(scale)) {
      this.rateScale = 0.0;
      return;
    }
    this.rateScale = MathUtil.clamp(scale, 0.0, 1.0);
  }

  double getEffectiveRate() {
    return baseRate * rateScale;
  }

  double calculate(double targetVolts) {
    double now = clock.getAsDouble();
    double elapsed = now - timestamp;
    timestamp = now;
    if (!Double.isFinite(targetVolts) || !Double.isFinite(elapsed)
        || elapsed < 0.0 || elapsed >= expirationSeconds) {
      voltage = 0.0;
      return voltage;
    }
    double effectiveRate = getEffectiveRate();
    double step = effectiveRate * Math.min(elapsed, maxStepSeconds);
    if (effectiveRate <= 0.0) {
      if (Math.abs(targetVolts) < Math.abs(voltage)) {
        voltage = targetVolts;
      }
    } else {
      voltage = voltage + MathUtil.clamp(targetVolts - voltage, -step, step);
    }
    return voltage;
  }

  /** Stops bypass the ramp */
  void reset() {
    voltage = 0.0;
    timestamp = clock.getAsDouble();
  }
}