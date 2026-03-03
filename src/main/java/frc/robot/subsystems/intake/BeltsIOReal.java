package frc.robot.subsystems.intake;

import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import frc.robot.generated.TunerConstants;

/** Real hardware implementation of {@link BeltsIO} using CTRE Kraken (TalonFX-style) devices. */
public class BeltsIOReal implements BeltsIO {
  private final TalonFX motorA;
  private final TalonFX motorB;
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private double lastOutput = 0.0;

  /**
   * Create a Belts IO.
   *
   * @param canA CAN ID for belt motor A
   * @param canB CAN ID for belt motor B
   */
  public BeltsIOReal(int canA, int canB) {
    motorA = new TalonFX(canA, TunerConstants.kCANBus);
    motorB = new TalonFX(canB, TunerConstants.kCANBus);
  }

  @Override
  public void updateInputs(BeltsIOInputs inputs) {
    inputs.connected = true;
    inputs.appliedVolts = lastOutput * 12.0;
  }

  @Override
  public void setOpenLoop(double output) {
    lastOutput = Math.max(-1.0, Math.min(1.0, output));
    motorA.setControl(voltageRequest.withOutput(lastOutput * 12.0));
    motorB.setControl(voltageRequest.withOutput(lastOutput * 12.0));
  }

  @Override
  public void stop() {
    lastOutput = 0.0;
    motorA.setControl(voltageRequest.withOutput(0.0));
    motorB.setControl(voltageRequest.withOutput(0.0));
  }
}
