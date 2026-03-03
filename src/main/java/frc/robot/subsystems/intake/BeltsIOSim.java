package frc.robot.subsystems.intake;

/** Simple simulated implementation of {@link BeltsIO}. */
public class BeltsIOSim implements BeltsIO {
  private final BeltsIOInputs inputs = new BeltsIOInputs();
  private double motorOutput = 0.0;

  @Override
  public void updateInputs(BeltsIOInputs inputs) {
    inputs.connected = true;
    inputs.appliedVolts = motorOutput * 12.0;
    inputs.velocity = motorOutput * 1.0; // arbitrary unit
  }

  @Override
  public void setOpenLoop(double output) {
    motorOutput = Math.max(-1.0, Math.min(1.0, output));
  }

  @Override
  public void stop() {
    motorOutput = 0.0;
  }

  // Package-visible helper for tests
  double getMotorOutput() {
    return motorOutput;
  }
}
