package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Rotations;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Shooter subsystem combining tilt and flywheel. */
public class Shooter extends SubsystemBase {
  private final TiltIO tiltIO;
  private final FlywheelIO flywheelIO;
  private final TurretIO turretIO;

  // Virtual continuous turret wrapper
  private final VirtualContinuousTurret virtualTurret;

  private final TiltIOInputsAutoLogged tiltInputs = new TiltIOInputsAutoLogged();
  private final FlywheelIOInputsAutoLogged flyInputs = new FlywheelIOInputsAutoLogged();
  private final TurretIOInputsAutoLogged turretInputs = new TurretIOInputsAutoLogged();

  // Reference position for ccw limit switch
  private Angle turretCCWReference = null;
  // Reference position for cw limit switch
  private Angle turretCWReference = null;
  // Reference position for tilt upper limit switch
  private Angle tiltUpperReference = null;
  // Reference position for tilt lower limit switch
  private Angle tiltLowerReference = null;
  // Track previous ccw limit state for edge detection
  private boolean prevTurretCCWLimit = false;
  // Track previous cw limit state for edge detection
  private boolean prevTurretCWLimit = false;
  // Track previous tilt upper limit state for edge detection
  private boolean prevTiltUpperLimit = false;
  // Track previous tilt lower limit state for edge detection
  private boolean prevTiltLowerLimit = false;

  // PID controllers for closed-loop control
  private final PIDController turretPID = new PIDController(2.0, 0.0, 0.1); // Tune as needed
  private final PIDController tiltPID = new PIDController(2.0, 0.0, 0.1); // Tune as needed
  private final PIDController flywheelPID = new PIDController(0.5, 0.0, 0.0); // Tune as needed

  // Target setpoints
  private Double turretTargetNorm = null;
  private Double tiltTargetNorm = null;
  private AngularVelocity flywheelTarget = null;

  public Shooter(TiltIO tiltIO, FlywheelIO flywheelIO, TurretIO turretIO) {
    this.tiltIO = tiltIO;
    this.flywheelIO = flywheelIO;
    this.turretIO = turretIO;
    this.virtualTurret = new VirtualContinuousTurret(turretIO, tiltIO);
  }

  /**
   * Set the continuous turret angle (continuous, in degrees, 0 = forward, increases CCW).
   *
   * @param angle position to rotate to(continuous, any value)
   */
  public void setAngle(Angle angle) {
    virtualTurret.setAngle(angle);
  }

  /**
   * Set the tilt (0 = vertical, 22 = 22 deg down from vertical).
   *
   * @param tiltDeg Tilt in degrees (0 to 22)
   */
  public void setTilt(Angle tilt) {
    virtualTurret.setTilt(tilt);
  }

  @Override
  public void periodic() {
    tiltIO.updateInputs(tiltInputs);
    flywheelIO.updateInputs(flyInputs);
    turretIO.updateInputs(turretInputs);
    Logger.processInputs("Shooter/Tilt", tiltInputs);
    Logger.processInputs("Shooter/Flywheel", flyInputs);
    Logger.processInputs("Shooter/Turret", turretInputs);

    // Detect rising edge of ccw limit switch
    if (turretInputs.ccwLimit && !prevTurretCCWLimit) {
      // Record reference position (in radians) when ccw limit is hit
      turretCCWReference = turretInputs.position;
    }
    prevTurretCCWLimit = turretInputs.ccwLimit;

    // Detect rising edge of cw limit switch
    if (turretInputs.cwLimit && !prevTurretCWLimit) {
      // Record reference position (in radians) when cw limit is hit
      turretCWReference = turretInputs.position;
    }
    prevTurretCWLimit = turretInputs.cwLimit;

    // Detect rising edge of tilt upper limit switch
    if (tiltInputs.upperLimit && !prevTiltUpperLimit) {
      // Record reference position (in radians) when upper limit is hit
      tiltUpperReference = tiltInputs.leftPosition;
    }
    prevTiltUpperLimit = tiltInputs.upperLimit;

    // Detect rising edge of tilt lower limit switch
    if (tiltInputs.lowerLimit && !prevTiltLowerLimit) {
      // Record reference position (in radians) when lower limit is hit
      tiltLowerReference = tiltInputs.rightPosition;
    }
    prevTiltLowerLimit = tiltInputs.lowerLimit;

    // PID control for turret
    if (turretTargetNorm != null && turretCCWReference != null && turretCWReference != null) {
      double min = turretCCWReference.in(Rotations);
      double max = turretCWReference.in(Rotations);
      double setpoint = min + (max - min) * (turretTargetNorm + 1) / 2.0;
      double current = turretInputs.position.in(Rotations);
      double output = turretPID.calculate(current, setpoint);
      setTurretOpenLoop(output);
    }

    // PID control for tilt
    if (tiltTargetNorm != null && tiltLowerReference != null && tiltUpperReference != null) {
      double min = tiltLowerReference.in(Rotations);
      double max = tiltUpperReference.in(Rotations);
      double setpoint = min + (max - min) * (tiltTargetNorm + 1) / 2.0;
      double current = tiltInputs.leftPosition.in(Rotations);
      double output = tiltPID.calculate(current, setpoint);
      setTiltOpenLoop(output);
    }

    // PID control for flywheel
    if (flywheelTarget != null) {
      double outerVel = flyInputs.outerVelocity.in(edu.wpi.first.units.Units.RotationsPerSecond);
      double setpoint = flywheelTarget.in(edu.wpi.first.units.Units.RotationsPerSecond);
      double output = flywheelPID.calculate(outerVel, setpoint);
      setFlywheelOpenLoop(output, output); // Both wheels same for now
    }
  }

  @AutoLogOutput
  public boolean tiltUpperLimit() {
    return tiltInputs.upperLimit;
  }

  @AutoLogOutput
  public boolean tiltLowerLimit() {
    return tiltInputs.lowerLimit;
  }

  @AutoLogOutput
  public boolean turretCWLimit() {
    return turretInputs.cwLimit;
  }

  @AutoLogOutput
  public boolean turretCCWLimit() {
    return turretInputs.ccwLimit;
  }

  /** Run tilt motors open-loop (positive raises). */
  public void setTiltOpenLoop(double speed) {
    // Prevent movement into a limit
    if (speed > 0 && tiltInputs.upperLimit) {
      tiltIO.stop();
      return;
    }
    if (speed < 0 && tiltInputs.lowerLimit) {
      tiltIO.stop();
      return;
    }
    tiltIO.setOpenLoop(speed);
    tiltTargetNorm = null; // Cancel PID if open-loop
  }

  /** Spin turret open-loop (positive is clockwise direction). Respects turret limit switches. */
  public void setTurretOpenLoop(double speed) {
    if (speed > 0 && turretInputs.cwLimit) {
      turretIO.stop();
      return;
    }
    if (speed < 0 && turretInputs.ccwLimit) {
      turretIO.stop();
      return;
    }
    turretIO.setOpenLoop(speed);
    turretTargetNorm = null; // Cancel PID if open-loop
  }

  /** Run flywheels open-loop. */
  public void setFlywheelOpenLoop(double outerSpeed, double innerSpeed) {
    flywheelIO.setOpenLoop(outerSpeed, innerSpeed);
    flywheelTarget = null; // Cancel PID if open-loop
  }

  /**
   * Set turret position using normalized [-1, 1] value, where 0 is midpoint between limits.
   *
   * @param position Angle (normalized: -1 = CCW limit, 0 = center, 1 = CW limit)
   */
  public void setTurretPosition(Angle position) {
    // Normalize input: -1 = CCW, 0 = center, 1 = CW
    turretTargetNorm = Math.max(-1.0, Math.min(1.0, position.in(Rotations)));
  }

  /**
   * Set tilt position using normalized [-1, 1] value, where 0 is midpoint between limits.
   *
   * @param position Angle (normalized: -1 = lower limit, 0 = center, 1 = upper limit)
   */
  public void setTiltPosition(Angle position) {
    tiltTargetNorm = Math.max(-1.0, Math.min(1.0, position.in(Rotations)));
  }

  /**
   * Set flywheel velocity using AngularVelocity.
   *
   * @param velocity AngularVelocity (target velocity)
   */
  public void setFlywheelVelocity(AngularVelocity velocity) {
    flywheelTarget = velocity;
  }

  /** Stop all shooter motors. */
  public void stop() {
    tiltIO.stop();
    flywheelIO.stop();
    turretIO.stop();
    tiltTargetNorm = null;
    turretTargetNorm = null;
    flywheelTarget = null;
  }

  /**
   * Returns a Command that moves the turret all the way ccw until the limit switch is activated.
   */
  public Command resetTurretCCW() {
    return Commands.run(
            () -> setTurretOpenLoop(-0.2), // Move ccw at moderate speed
            this)
        .until(() -> turretInputs.ccwLimit)
        .finallyDo(this::stop);
  }

  /** Returns a Command that moves the turret all the way cw until the limit switch is activated. */
  public Command resetTurretCW() {
    return Commands.run(
            () -> setTurretOpenLoop(0.2), // Move cw at moderate speed
            this)
        .until(() -> turretInputs.cwLimit)
        .finallyDo(this::stop);
  }

  /**
   * Returns a Command that moves the tilt all the way up until the upper limit switch is activated.
   */
  public Command resetTiltUp() {
    return Commands.run(
            () -> setTiltOpenLoop(0.2), // Move up at moderate speed
            this)
        .until(() -> tiltInputs.upperLimit)
        .finallyDo(this::stop);
  }

  /**
   * Returns a Command that moves the tilt all the way down until the lower limit switch is
   * activated.
   */
  public Command resetTiltDown() {
    return Commands.run(
            () -> setTiltOpenLoop(-0.2), // Move down at moderate speed
            this)
        .until(() -> tiltInputs.lowerLimit)
        .finallyDo(this::stop);
  }

  /**
   * Resolve both CW and CCW turret limits
   *
   * @return
   */
  public Command resetTurret() {
    // Run turret and tilt resets in parallel
    return Commands.parallel(
        Commands.sequence(resetTurretCCW(), resetTurretCW()),
        Commands.sequence(resetTiltDown(), resetTiltUp()));
  }
}
