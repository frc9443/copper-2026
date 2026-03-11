package frc.robot.subsystems.shooter;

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
  public boolean turretLeftLimit() {
    return turretInputs.leftLimit;
  }

  @AutoLogOutput
  public boolean turretRightLimit() {
    return turretInputs.rightLimit;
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
    if (speed > 0 && turretInputs.rightLimit) {
      turretIO.stop();
      return;
    }
    if (speed < 0 && turretInputs.leftLimit) {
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
}
