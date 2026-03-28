package frc.robot.subsystems.old_shooter;

import static edu.wpi.first.units.Units.Radians;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Shooter subsystem combining tilt and flywheel. */
public class Shooter extends SubsystemBase {
  // Tunable right limit offset (radians)
  private static final LoggedTunableNumber kTurretRightLimitOffset =
      new LoggedTunableNumber("Shooter/TurretRightLimitOffset", 10.5);
  private final TiltIO tiltIO;
  private final FlywheelIO flywheelIO;
  private final TurretIO turretIO;

  private final TiltIOInputsAutoLogged tiltInputs = new TiltIOInputsAutoLogged();
  private final FlywheelIOInputsAutoLogged flyInputs = new FlywheelIOInputsAutoLogged();
  private final TurretIOInputsAutoLogged turretInputs = new TurretIOInputsAutoLogged();

  // Reference position for left limit switch
  private Angle turretLeftReference = null;
  // Track previous left limit state for edge detection
  private boolean prevTurretLeftLimit = false;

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

    // Detect rising edge of left limit switch
    if (turretInputs.leftLimit && !prevTurretLeftLimit) {
      // Record reference position (in radians) when left limit is hit
      turretLeftReference = turretInputs.position;
    }
    prevTurretLeftLimit = turretInputs.leftLimit;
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
    // Simulate right limit switch if real switch is absent
    // Assume turretInputs.position is in radians
    // If right limit switch is not present, simulate
    // If right limit switch is present, use it
    // For now, always simulate (remove this if real switch is restored)
    // If reference not set, cannot simulate right limit
    if (turretLeftReference == null) {
      return false;
    }
    // Calculate travel as Angle difference
    Angle turretTravel = turretInputs.position.minus(turretLeftReference);
    boolean simulatedRightLimit = turretTravel.gte(Radians.of(kTurretRightLimitOffset.get()));
    return simulatedRightLimit;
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
    // Use simulated right limit
    Angle turretTravel = Radians.of(0);
    boolean simulatedRightLimit = false;
    if (turretLeftReference != null) {
      turretTravel = turretInputs.position.minus(turretLeftReference);
      simulatedRightLimit = turretTravel.gte(Radians.of(kTurretRightLimitOffset.get()));
    }
    if (speed > 0 && simulatedRightLimit) {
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

  /**
   * Returns a Command that moves the turret all the way left until the limit switch is activated.
   */
  public Command resetTurretLeft() {
    return Commands.run(
            () -> setTurretOpenLoop(-0.2), // Move left at moderate speed
            this)
        .until(() -> turretInputs.leftLimit)
        .finallyDo(this::stop);
  }
}
