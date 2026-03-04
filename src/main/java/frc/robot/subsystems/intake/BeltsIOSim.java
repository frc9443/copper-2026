package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulated implementation of {@link BeltsIO} using two DCMotorSim instances. */
public class BeltsIOSim implements BeltsIO {
  private static final DCMotor BELT_MOTOR = DCMotor.getKrakenX60Foc(1);
  private static final double BELT_MOI = 0.001; // kg*m^2
  private static final double BELT_GEAR_RATIO = 1.0;

  private final DCMotorSim outerSim;
  private final DCMotorSim innerSim;

  private double outerOutput = 0.0;
  private double innerOutput = 0.0;

  public BeltsIOSim() {
    outerSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(BELT_MOTOR, BELT_MOI, BELT_GEAR_RATIO), BELT_MOTOR);
    innerSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(BELT_MOTOR, BELT_MOI, BELT_GEAR_RATIO), BELT_MOTOR);
  }

  @Override
  public void updateInputs(BeltsIOInputs inputs) {
    outerSim.setInputVoltage(outerOutput * 12.0);
    innerSim.setInputVoltage(innerOutput * 12.0);
    outerSim.update(0.02);
    innerSim.update(0.02);

    inputs.connected = true;
    inputs.outerAppliedVolts = Volts.of(outerSim.getInputVoltage());
    inputs.outerVelocity = RotationsPerSecond.of(outerSim.getAngularVelocityRPM() / 60.0);
    inputs.outerCurrentAmps = Amps.of(Math.abs(outerSim.getCurrentDrawAmps()));
    inputs.innerAppliedVolts = Volts.of(innerSim.getInputVoltage());
    inputs.innerVelocity = RotationsPerSecond.of(innerSim.getAngularVelocityRPM() / 60.0);
    inputs.innerCurrentAmps = Amps.of(Math.abs(innerSim.getCurrentDrawAmps()));
  }

  @Override
  public void setOpenLoop(double outerSpeed, double innerSpeed) {
    outerOutput = Math.max(-1.0, Math.min(1.0, outerSpeed));
    innerOutput = Math.max(-1.0, Math.min(1.0, innerSpeed));
  }

  @Override
  public void stop() {
    outerOutput = 0.0;
    innerOutput = 0.0;
  }

  // Package-visible helpers for tests
  double getOuterMotorOutput() {
    return outerOutput;
  }

  double getInnerMotorOutput() {
    return innerOutput;
  }
}
