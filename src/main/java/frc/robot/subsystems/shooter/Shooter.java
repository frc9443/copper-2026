package frc.robot.subsystems.shooter;

import edu.wpi.first.units.measure.Angle;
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

  private final TiltIOInputsAutoLogged tiltInputs = new TiltIOInputsAutoLogged();
  private final FlywheelIOInputsAutoLogged flyInputs = new FlywheelIOInputsAutoLogged();
  private final TurretIOInputsAutoLogged turretInputs = new TurretIOInputsAutoLogged();

  // Reference position for ccw limit switch
  private Angle turretCCWReference = null;
  // Reference position for cw limit switch
  private Angle turretCWReference = null;
  // Track previous ccw limit state for edge detection
  private boolean prevTurretCCWLimit = false;
  // Track previous cw limit state for edge detection
  private boolean prevTurretCWLimit = false;

  public Shooter(TiltIO tiltIO, FlywheelIO flywheelIO, TurretIO turretIO) {
    this.tiltIO = tiltIO;
    this.flywheelIO = flywheelIO;
    this.turretIO = turretIO;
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
  }

  /** Spin turret open-loop (positive direction). Respects turret limit switches. */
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
  }

  /** Run flywheels open-loop. */
  public void setFlywheelOpenLoop(double outerSpeed, double innerSpeed) {
    flywheelIO.setOpenLoop(outerSpeed, innerSpeed);
  }

  /** Stop all shooter motors. */
  public void stop() {
    tiltIO.stop();
    flywheelIO.stop();
    turretIO.stop();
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
   * Resolve both CW and CCW turret limits
   *
   * @return
   */
  public Command resetTurret() {
    return Commands.sequence(resetTurretCCW(), resetTurretCW());
  }
}
