package frc.robot.subsystems.hopper;

import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

/** Real hardware implementation of {@link DrumIO}. */
public class DrumIOReal implements DrumIO {
  private final TalonFX drumMotor;
  private final MotionMagicVelocityVoltage drumVoltageRequest = new MotionMagicVelocityVoltage(10);
  private final StatusSignal<AngularVelocity> drumVelocity;
  private final StatusSignal<Voltage> drumAppliedVolts;
  private final StatusSignal<Current> drumCurrent;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a DrumIOReal.
   *
   * @param drumCanId CAN ID for the drum (Kraken X44/TalonFX)
   * @param canbus CAN bus for the device
   */
  public DrumIOReal(int drumCanId, CANBus canbus) {
    drumMotor = new TalonFX(drumCanId, canbus);

    var talonCfg = new TalonFXConfiguration();
    talonCfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    talonCfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    tryUntilOk(5, () -> drumMotor.getConfigurator().apply(talonCfg, 0.25));

    drumVelocity = drumMotor.getVelocity();
    drumAppliedVolts = drumMotor.getMotorVoltage();
    drumCurrent = drumMotor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, drumVelocity, drumAppliedVolts, drumCurrent);
    ParentDevice.optimizeBusUtilizationForAll(drumMotor);
  }

  @Override
  public void updateInputs(DrumIOInputs inputs) {
    var drumStatus = BaseStatusSignal.refreshAll(drumVelocity, drumAppliedVolts, drumCurrent);
    inputs.connected = connectedDebounce.calculate(drumStatus.isOK());
    inputs.drumAppliedVolts = drumAppliedVolts.getValue();
    inputs.drumVelocity = drumVelocity.getValue();
    inputs.drumCurrentAmps = drumCurrent.getValue();
  }

  @Override
  public void setDrumOpenLoop(double output) {
    drumMotor.setControl(drumVoltageRequest);
  }

  @Override
  public void stop() {
    drumMotor.stopMotor();
  }
}
