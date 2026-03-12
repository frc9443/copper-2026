package frc.robot.subsystems.intake;

import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

/** Real hardware implementation of {@link BeltsIO} using CTRE TalonFX devices. */
public class BeltsIOReal implements BeltsIO {
  private final TalonFX outerMotor;
  private final TalonFX innerMotor;
  private final VoltageOut voltageRequest = new VoltageOut(0);

  private final StatusSignal<AngularVelocity> outerVelocity;
  private final StatusSignal<Voltage> outerAppliedVolts;
  private final StatusSignal<Current> outerCurrent;
  private final StatusSignal<AngularVelocity> innerVelocity;
  private final StatusSignal<Voltage> innerAppliedVolts;
  private final StatusSignal<Current> innerCurrent;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a Belts IO.
   *
   * @param outerCanId CAN ID for the outer belt motor
   * @param innerCanId CAN ID for the inner belt motor
   * @param canbus CAN bus name
   */
  public BeltsIOReal(int outerCanId, int innerCanId, CANBus canbus) {
    outerMotor = new TalonFX(outerCanId, canbus);
    innerMotor = new TalonFX(innerCanId, canbus);

    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    tryUntilOk(5, () -> outerMotor.getConfigurator().apply(config, 0.25));
    tryUntilOk(5, () -> innerMotor.getConfigurator().apply(config, 0.25));

    outerVelocity = outerMotor.getVelocity();
    outerAppliedVolts = outerMotor.getMotorVoltage();
    outerCurrent = outerMotor.getStatorCurrent();
    innerVelocity = innerMotor.getVelocity();
    innerAppliedVolts = innerMotor.getMotorVoltage();
    innerCurrent = innerMotor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        outerVelocity,
        outerAppliedVolts,
        outerCurrent,
        innerVelocity,
        innerAppliedVolts,
        innerCurrent);
    ParentDevice.optimizeBusUtilizationForAll(outerMotor, innerMotor);
  }

  @Override
  public void updateInputs(BeltsIOInputs inputs) {
    var outerStatus = BaseStatusSignal.refreshAll(outerVelocity, outerAppliedVolts, outerCurrent);
    var innerStatus = BaseStatusSignal.refreshAll(innerVelocity, innerAppliedVolts, innerCurrent);
    inputs.connected = connectedDebounce.calculate(outerStatus.isOK() && innerStatus.isOK());
    inputs.outerAppliedVolts = outerAppliedVolts.getValue();
    inputs.outerVelocity = outerVelocity.getValue();
    inputs.outerCurrentAmps = outerCurrent.getValue();
    inputs.innerAppliedVolts = innerAppliedVolts.getValue();
    inputs.innerVelocity = innerVelocity.getValue();
    inputs.innerCurrentAmps = innerCurrent.getValue();
  }

  @Override
  public void setOpenLoop(double outerSpeed, double innerSpeed) {
    outerMotor.setControl(voltageRequest.withOutput(outerSpeed * -12.0));
    innerMotor.setControl(voltageRequest.withOutput(innerSpeed * -12.0));
  }

  @Override
  public void stop() {
    outerMotor.setControl(voltageRequest.withOutput(0.0));
    innerMotor.setControl(voltageRequest.withOutput(0.0));
  }
}
