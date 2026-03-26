package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulated implementation of {@link TurretIO} using a DCMotorSim and simple angular limits. */
public class TurretIOSim implements TurretIO {
  private static final DCMotor TURRET_MOTOR = DCMotor.getKrakenX60Foc(1);
  private static final double TURRET_MOI = 0.002;
  private static final double TURRET_GEAR_RATIO = 1.0;

  private final DCMotorSim turretSim;
  private double output = 0.0;

  // Maximum rotations from center until limit switches trigger (e.g., 0.25 = 90°)
  private static final double MAX_ROTATIONS = 0.25;

  public TurretIOSim() {
    turretSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(TURRET_MOTOR, TURRET_MOI, TURRET_GEAR_RATIO),
            TURRET_MOTOR);
  }

  @Override
  public void updateInputs(TurretIOInputs inputs) {
    turretSim.setInputVoltage(output * 12.0);
    turretSim.update(0.02);

    // PID position control
    double currentRot = turretSim.getAngularPositionRad() / (2.0 * Math.PI);
    double pidOutput = positionPID.calculate(currentRot, targetPositionRotations);
    output = Math.max(-1.0, Math.min(1.0, pidOutput));

    inputs.connected = true;
    inputs.position = Rotations.of(turretSim.getAngularPositionRad() / (2.0 * Math.PI));
    inputs.appliedVolts = Volts.of(turretSim.getInputVoltage());
    inputs.currentAmps = Amps.of(Math.abs(turretSim.getCurrentDrawAmps()));

    double rotations = turretSim.getAngularPositionRad() / (2.0 * Math.PI);
    inputs.ccwLimit = rotations <= -MAX_ROTATIONS;
    inputs.cwLimit = rotations >= MAX_ROTATIONS;

    // Safety: stop if a limit switch is reached
    if (inputs.ccwLimit || inputs.cwLimit) {
      turretSim.setInputVoltage(0.0);
      output = 0.0;
    }
  }

  @Override
  public void setOpenLoop(double speed) {
    output = Math.max(-1.0, Math.min(1.0, speed));
  }

  // PID controller for position control
  private final PIDController positionPID = new PIDController(8.0, 0.0, 0.2); // Tune as needed
  private double targetPositionRotations = 0.0;

  @Override
  public void setPosition(edu.wpi.first.units.measure.Angle position) {
    // Set target position in rotations
    targetPositionRotations = position.in(Rotations);
  }

  @Override
  public void stop() {
    output = 0.0;
  }

  // Package-visible helper
  double getOutput() {
    return output;
  }
}
