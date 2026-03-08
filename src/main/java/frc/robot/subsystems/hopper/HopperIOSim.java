package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulated implementation of {@link HopperIO} using DCMotorSim for drum and feeders. */
public class HopperIOSim implements HopperIO {
  private static final DCMotor DRUM_MOTOR = DCMotor.getKrakenX60Foc(1);
  private static final DCMotor FEED_MOTOR = DCMotor.getKrakenX60Foc(1);

  private static final double DRUM_MOI = 0.002;
  private static final double FEED_MOI = 0.001;
  private static final double GEAR = 1.0;

  private final DCMotorSim drumSim;
  private final DCMotorSim feedSim;

  private double drumOutput = 0.0;
  private double feedOutput = 0.0;

  public HopperIOSim() {
    drumSim =
        new DCMotorSim(LinearSystemId.createDCMotorSystem(DRUM_MOTOR, DRUM_MOI, GEAR), DRUM_MOTOR);
    feedSim =
        new DCMotorSim(LinearSystemId.createDCMotorSystem(FEED_MOTOR, FEED_MOI, GEAR), FEED_MOTOR);
  }

  @Override
  public void updateInputs(HopperIOInputs inputs) {
    drumSim.setInputVoltage(drumOutput * 12.0);
    feedSim.setInputVoltage(feedOutput * 12.0);
    drumSim.update(0.02);
    feedSim.update(0.02);

    inputs.connected = true;
    inputs.drumAppliedVolts = Volts.of(drumSim.getInputVoltage());
    inputs.drumVelocity = RotationsPerSecond.of(drumSim.getAngularVelocityRPM() / 60.0);
    inputs.drumCurrentAmps = Amps.of(Math.abs(drumSim.getCurrentDrawAmps()));

    inputs.feederAppliedVolts = Volts.of(feedSim.getInputVoltage());
    inputs.feederVelocity = RotationsPerSecond.of(feedSim.getAngularVelocityRPM() / 60.0);
    inputs.feederCurrentAmps = Amps.of(Math.abs(feedSim.getCurrentDrawAmps()));

    // Basic sim rule: a ball is present if feeder is stopped and drum is on (simple placeholder)
    inputs.ballPresent = Math.abs(feedOutput) < 1e-6 && Math.abs(drumOutput) > 0.1;
  }

  @Override
  public void setDrumOpenLoop(double output) {
    drumOutput = Math.max(-1.0, Math.min(1.0, output));
  }

  @Override
  public void setFeederOpenLoop(double output) {
    feedOutput = Math.max(-1.0, Math.min(1.0, output));
  }

  @Override
  public void stop() {
    drumOutput = 0.0;
    feedOutput = 0.0;
  }
}
