package frc.robot.subsystems.intake;

/** Simple simulated implementation of {@link SpoolIO}. */
public class SpoolIOSim implements SpoolIO {
  private final SpoolIOInputs inputs = new SpoolIOInputs();
  private double motorOutput = 0.0;

  @Override
  public void updateInputs(SpoolIOInputs inputs) {
    // Simple sim: if motor output > 0.2 then consider extended, < -0.2 retracted
    inputs.connected = true;
    inputs.appliedVolts = motorOutput * 12.0;
    if (motorOutput > 0.2) {
      inputs.extended = true;
    } else if (motorOutput < -0.2) {
      inputs.extended = false;
    }
  }

  @Override
  public void setOpenLoop(double output) {
    motorOutput = Math.max(-1.0, Math.min(1.0, output));
  }

  @Override
  public void stop() {
    motorOutput = 0.0;
  }

  // Package-visible helpers for tests
  double getMotorOutput() {
    return motorOutput;
  }

  boolean isExtended() {
    return motorOutput > 0.2;
  }
}
