package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulated implementation of {@link DrumIO} using DCMotorSim. */
public class DrumIOSim implements DrumIO {
  private static final DCMotor DRUM_MOTOR = DCMotor.getKrakenX60Foc(1);
  private static final double DRUM_MOI = 0.002;
  private static final double GEAR = 1.0;

  private final DCMotorSim drumSim;
  private double drumOutput = 0.0;

  public DrumIOSim() {
    drumSim =
        new DCMotorSim(LinearSystemId.createDCMotorSystem(DRUM_MOTOR, DRUM_MOI, GEAR), DRUM_MOTOR);
  }

  @Override
  public void updateInputs(DrumIOInputs inputs) {
    drumSim.setInputVoltage(drumOutput * 12.0);
    drumSim.update(0.02);

    inputs.connected = true;
    inputs.drumAppliedVolts = Volts.of(drumSim.getInputVoltage());
    inputs.drumVelocity = RotationsPerSecond.of(drumSim.getAngularVelocityRPM() / 60.0);
    inputs.drumCurrentAmps = Amps.of(Math.abs(drumSim.getCurrentDrawAmps()));
  }

  @Override
  public void setDrumOpenLoop(double output) {
    drumOutput = Math.max(-1.0, Math.min(1.0, output));
  }

  @Override
  public void stop() {
    drumOutput = 0.0;
  }
}
