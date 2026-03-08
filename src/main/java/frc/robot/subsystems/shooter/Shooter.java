package frc.robot.subsystems.shooter;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;

/** Shooter subsystem combining tilt and flywheel. */
public class Shooter extends SubsystemBase {
  private final TiltIO tiltIO;
  private final FlywheelIO flywheelIO;
  private final TurretIO turretIO;

  private final TiltIO.TiltIOInputs tiltInputs = new TiltIO.TiltIOInputs();
  private final FlywheelIO.FlywheelIOInputs flyInputs = new FlywheelIO.FlywheelIOInputs();
  private final TurretIO.TurretIOInputs turretInputs = new TurretIO.TurretIOInputs();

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
  }

  @AutoLogOutput
  public boolean leftLimit() {
    return tiltInputs.leftLimit;
  }

  @AutoLogOutput
  public boolean rightLimit() {
    return tiltInputs.rightLimit;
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
    if (speed > 0 && tiltInputs.rightLimit) {
      tiltIO.stop();
      return;
    }
    if (speed < 0 && tiltInputs.leftLimit) {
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
