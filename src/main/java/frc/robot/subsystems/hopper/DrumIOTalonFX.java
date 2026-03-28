package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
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
import frc.robot.util.LoggedTunableNumber;

/** Real hardware implementation of {@link DrumIO}. */
public class DrumIOTalonFX implements DrumIO {
  // Tunable gear ratio for drum
  private static final LoggedTunableNumber kDrumGearRatio =
      new LoggedTunableNumber("Hopper/DrumGearRatio", 48.0 / 20.0);

  private final TalonFX drumMotor;
  private final MotionMagicVelocityVoltage drumRunner =
      new MotionMagicVelocityVoltage(RotationsPerSecond.of(2.5 * kDrumGearRatio.get()));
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
  public DrumIOTalonFX(int drumCanId, CANBus canbus) {
    drumMotor = new TalonFX(drumCanId, canbus);

    var talonCfg =
        new TalonFXConfiguration()
            .withMotorOutput(
                new MotorOutputConfigs()
                    .withNeutralMode(NeutralModeValue.Coast)
                    .withInverted(InvertedValue.CounterClockwise_Positive))
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withSupplyCurrentLimit(Amps.of(40.0))
                    .withSupplyCurrentLimitEnable(true))
            .withMotionMagic(
                new MotionMagicConfigs()
                    .withMotionMagicAcceleration(
                        RotationsPerSecondPerSecond.of(2.5 * kDrumGearRatio.get()))
                    .withMotionMagicJerk(5.0))
            .withSlot0(new Slot0Configs().withKP(8.0).withKI(0.35).withKD(0.0).withKV(0.0));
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
    // drumMotor.setControl(drumVoltageRequest);
    if (output > 0.1) {
      drumMotor.setControl(drumRunner);
    } else {
      drumMotor.stopMotor();
    }
  }

  @Override
  public void stop() {
    drumMotor.stopMotor();
  }
}
