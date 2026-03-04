package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;
import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DigitalInput;

/** Real hardware implementation of {@link SpoolIO} using a CTRE TalonFX device. */
public class SpoolIOReal implements SpoolIO {
  private static final double RETRACT_VOLTS = 6.0;

  private final TalonFX motor;
  private final DigitalInput limitSwitch;
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> current;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a Spool IO.
   *
   * @param canId CAN ID for the TalonFX controlling the spool
   * @param canbus CAN bus name
   * @param dioPort RoboRIO DIO port for the fully-retracted limit switch
   */
  public SpoolIOReal(int canId, String canbus, int dioPort) {
    motor = new TalonFX(canId, canbus);
    limitSwitch = new DigitalInput(dioPort);

    var config = new TalonFXConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    tryUntilOk(5, () -> motor.getConfigurator().apply(config, 0.25));

    appliedVolts = motor.getMotorVoltage();
    current = motor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, appliedVolts, current);
    ParentDevice.optimizeBusUtilizationForAll(motor);
  }

  @Override
  public void updateInputs(SpoolIOInputs inputs) {
    var status = BaseStatusSignal.refreshAll(appliedVolts, current);
    inputs.connected = connectedDebounce.calculate(status.isOK());
    inputs.fullyRetracted = limitSwitch.get();
    inputs.appliedVolts = appliedVolts.getValue();
    inputs.currentAmps = current.getValue();

    // Safety: stop motor when limit switch triggers
    if (inputs.fullyRetracted) {
      motor.setControl(neutralRequest);
    }
  }

  @Override
  public void extend() {
    motor.setControl(neutralRequest); // Coast mode - spring extends the intake
  }

  @Override
  public void retract() {
    motor.setControl(voltageRequest.withOutput(-RETRACT_VOLTS));
  }
}
