package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulated implementation of {@link SpoolIO} using a DCMotorSim. */
public class SpoolIOSim implements SpoolIO {
  /** Time in seconds for the spring to fully extend the intake. */
  private static final double EXTENSION_TIME_SECONDS = 1.0;

  /** Motor rotations required to fully retract the intake. */
  private static final double RETRACT_ROTATIONS = 20.0;

  private static final DCMotor SPOOL_MOTOR = DCMotor.getKrakenX60Foc(1);
  private static final double SPOOL_MOI = 0.001; // kg*m^2
  private static final double SPOOL_GEAR_RATIO = 1.0;

  private final DCMotorSim spoolSim;

  private boolean extending = false;
  private boolean retracting = false;
  private double extensionElapsedSeconds = 0.0;
  private double retractionStartRotations = 0.0;
  private boolean fullyRetracted = true; // starts retracted

  public SpoolIOSim() {
    spoolSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(SPOOL_MOTOR, SPOOL_MOI, SPOOL_GEAR_RATIO),
            SPOOL_MOTOR);
  }

  @Override
  public void updateInputs(SpoolIOInputs inputs) {
    double dtSeconds = 0.02;

    if (retracting && !fullyRetracted) {
      spoolSim.setInputVoltage(-6.0);
      spoolSim.update(dtSeconds);
      double rotations =
          Math.abs(spoolSim.getAngularPositionRad() / (2.0 * Math.PI) - retractionStartRotations);
      if (rotations >= RETRACT_ROTATIONS) {
        fullyRetracted = true;
        retracting = false;
        spoolSim.setInputVoltage(0.0);
      }
    } else if (extending) {
      spoolSim.setInputVoltage(0.0);
      spoolSim.update(dtSeconds);
      extensionElapsedSeconds += dtSeconds;
      if (extensionElapsedSeconds >= EXTENSION_TIME_SECONDS) {
        extending = false;
        fullyRetracted = false;
      }
    } else {
      spoolSim.setInputVoltage(0.0);
      spoolSim.update(dtSeconds);
    }

    inputs.connected = true;
    inputs.fullyRetracted = fullyRetracted;
    inputs.appliedVolts = Volts.of(spoolSim.getInputVoltage());
    inputs.currentAmps = Amps.of(Math.abs(spoolSim.getCurrentDrawAmps()));
  }

  @Override
  public void extend() {
    extending = true;
    retracting = false;
    extensionElapsedSeconds = 0.0;
  }

  @Override
  public void retract() {
    if (!fullyRetracted && !retracting) {
      retracting = true;
      extending = false;
      retractionStartRotations = spoolSim.getAngularPositionRad() / (2.0 * Math.PI);
    }
  }

  // Package-visible helper for tests: immediately set the spool to the extended state
  void simForceExtended() {
    fullyRetracted = false;
    extending = false;
    retracting = false;
  }
}
