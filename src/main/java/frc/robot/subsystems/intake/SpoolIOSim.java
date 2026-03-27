package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulated implementation of {@link SpoolIO} using a DCMotorSim. */
public class SpoolIOSim implements SpoolIO {
  /** Motor rotations required to fully retract or extend the intake. */
  private static final double RETRACT_ROTATIONS = 20.0;

  /** Voltage applied during active extension (must match SpoolIOReal.EXTEND_VOLTS). */
  private static final double EXTEND_VOLTS = 3.0;

  private static final DCMotor SPOOL_MOTOR = DCMotor.getNeoVortex(1);
  private static final double SPOOL_MOI = 0.001; // kg*m^2
  private static final double SPOOL_GEAR_RATIO = 1.0;

  private final DCMotorSim spoolSim;

  private boolean extending = false;
  private boolean retracting = false;
  private double extensionStartRotations = 0.0;
  private double retractionStartRotations = 0.0;
  private boolean fullyRetracted = true; // starts retracted
  private boolean fullyExtended = false;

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
        fullyExtended = false;
        retracting = false;
        spoolSim.setInputVoltage(0.0);
      }
    } else if (extending && !fullyExtended) {
      spoolSim.setInputVoltage(EXTEND_VOLTS);
      spoolSim.update(dtSeconds);
      double rotations =
          Math.abs(spoolSim.getAngularPositionRad() / (2.0 * Math.PI) - extensionStartRotations);
      if (rotations >= RETRACT_ROTATIONS) {
        fullyExtended = true;
        fullyRetracted = false;
        extending = false;
        spoolSim.setInputVoltage(0.0);
      }
    } else {
      spoolSim.setInputVoltage(0.0);
      spoolSim.update(dtSeconds);
    }

    inputs.connected = true;
    inputs.fullyRetracted = fullyRetracted;
    inputs.fullyExtended = fullyExtended;
    inputs.armPosition =
        inputs.motorPosition = Rotations.of(spoolSim.getAngularPositionRad() / (2.0 * Math.PI));
    inputs.appliedVolts = Volts.of(spoolSim.getInputVoltage());
    inputs.currentAmps = Amps.of(Math.abs(spoolSim.getCurrentDrawAmps()));
  }

  @Override
  public void extend() {
    if (!fullyExtended && !extending) {
      extending = true;
      retracting = false;
      extensionStartRotations = spoolSim.getAngularPositionRad() / (2.0 * Math.PI);
    }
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
    fullyExtended = true;
    extending = false;
    retracting = false;
  }
}
