package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Degrees;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.units.measure.Angle;

/**
 * VirtualContinuousTurret wraps a physical 180-degree turret and tilt mechanism to present a
 * continuous rotation turret with tilt from 0 (vertical) to 22 degrees down from vertical. If a
 * rotation beyond 180 is requested, the turret spins back 180 degrees and the tilt is inverted,
 * switching the "active" side.
 */
public class VirtualContinuousTurret {
  private final TurretIO turret;
  private final TiltIO tilt;

  // Track which side is active (false = normal, true = inverted)
  private boolean inverted = false;
  // Track the last setpoint for logic
  private double lastVirtualAngle = 0.0;

  public VirtualContinuousTurret(TurretIO turret, TiltIO tilt) {
    this.turret = turret;
    this.tilt = tilt;
  }

  /**
   * Set the virtual turret angle (continuous, in degrees, 0 = forward, increases CCW).
   *
   * @param angleDeg Virtual angle in degrees (continuous, any value)
   */
  public void setAngle(Angle angle) {
    // Normalize to [0, 360) degrees
    double angleDeg = angle.in(Degrees);
    double normAngle = ((angleDeg % 360) + 360) % 360;

    // Map to [0, 180] physical range
    boolean newInverted = inverted;
    if (normAngle <= 180) {
      newInverted = false;
    } else {
      newInverted = true;
      normAngle = normAngle - 180; // Map to [0, 180]
    }
    // If crossing sides, spin turret and invert
    if (newInverted != inverted) {
      // Optionally: add logic to spin shortest path
      inverted = newInverted;
    }
    lastVirtualAngle = angleDeg;
    // Set physical turret position (convert to rotations: 180 deg = 0.5 rotations)
    turret.setPosition(Degrees.of(normAngle));
  }

  /**
   * Set the virtual tilt (0 = vertical, 22 = 22 deg down from vertical).
   *
   * @param tiltDeg Tilt in degrees (0 to 22)
   */
  public void setTilt(Angle tiltAngle) {
    // Clamp to [0 deg, 22 deg]
    double clampedTilt = MathUtil.clamp(tiltAngle.in(Degrees), 0, 22);
    if (inverted) {
      // If inverted, flip tilt to mirror (0 = vertical, -22 = 22 deg down)
      clampedTilt = -clampedTilt;
    }
    // Set physical tilt position
    tilt.setPosition(Degrees.of(clampedTilt));
  }

  /** Returns true if the turret is currently inverted ("back side" active) */
  public boolean isInverted() {
    return inverted;
  }

  /** Returns the last requested virtual angle (deg) */
  public double getLastVirtualAngle() {
    return lastVirtualAngle;
  }
}
