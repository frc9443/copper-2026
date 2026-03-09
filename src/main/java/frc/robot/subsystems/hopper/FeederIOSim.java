package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulated implementation of {@link FeederIO} using DCMotorSim. */
public class FeederIOSim implements FeederIO {
  private static final DCMotor FEED_MOTOR = DCMotor.getNeoVortex(1);
  private static final double FEED_MOI = 0.001;
  private static final double GEAR = 1.0;

  private final DCMotorSim frontSim;
  private final DCMotorSim backSim;

  private double feedOutput = 0.0;

  public FeederIOSim() {
    frontSim =
        new DCMotorSim(LinearSystemId.createDCMotorSystem(FEED_MOTOR, FEED_MOI, GEAR), FEED_MOTOR);
    backSim =
        new DCMotorSim(LinearSystemId.createDCMotorSystem(FEED_MOTOR, FEED_MOI, GEAR), FEED_MOTOR);
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    frontSim.setInputVoltage(feedOutput * 12.0);
    backSim.setInputVoltage(feedOutput * 12.0);
    frontSim.update(0.02);
    backSim.update(0.02);

    inputs.connected = true;

    inputs.frontFeederAppliedVolts = Volts.of(frontSim.getInputVoltage());
    inputs.frontFeederVelocity = RotationsPerSecond.of(frontSim.getAngularVelocityRPM() / 60.0);
    inputs.frontFeederCurrentAmps = Amps.of(Math.abs(frontSim.getCurrentDrawAmps()));

    inputs.backFeederAppliedVolts = Volts.of(backSim.getInputVoltage());
    inputs.backFeederVelocity = RotationsPerSecond.of(backSim.getAngularVelocityRPM() / 60.0);
    inputs.backFeederCurrentAmps = Amps.of(Math.abs(backSim.getCurrentDrawAmps()));

    // Basic sim rule: a ball is present if feeders are stopped (simple placeholder)
    inputs.ballPresent = Math.abs(feedOutput) < 1e-6;
  }

  @Override
  public void setFeederOpenLoop(double output) {
    feedOutput = Math.max(-1.0, Math.min(1.0, output));
  }

  @Override
  public void stop() {
    feedOutput = 0.0;
  }
}
