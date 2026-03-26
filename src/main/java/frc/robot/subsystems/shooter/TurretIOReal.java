package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecondPerSecond;
import static edu.wpi.first.units.Units.Volts;
import static frc.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotionMagicConfigs;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.DigitalInput;

/** Real hardware implementation of {@link TurretIO} using CTRE TalonFX (Kraken X44). */
public class TurretIOReal implements TurretIO {
  private final TalonFX turretMotor;
  private final VoltageOut voltageRequest = new VoltageOut(0);

  // MotionMagicVoltage control for position
  private final MotionMagicVoltage motionMagic = new MotionMagicVoltage(0);

  private final StatusSignal<Angle> position;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> current;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  private final DigitalInput cwLimitSwitch;
  private final DigitalInput ccwLimitSwitch;

  /**
   * Create a Turret IO.
   *
   * @param canId CAN ID for the Kraken X44 (TalonFX)
   * @param cwLimitDio RoboRIO DIO port for clockwise limit switch (e.g., 3)
   * @param ccwLimitDio RoboRIO DIO port for counter-clockwise limit switch (e.g., 5)
   */
  public TurretIOReal(int canId, int cwLimitDio, int ccwLimitDio) {

    turretMotor = new TalonFX(canId);

    TalonFXConfiguration config =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withSupplyCurrentLimit(Amps.of(35.0))
                    .withSupplyCurrentLimitEnable(true))
            .withMotionMagic(
                new MotionMagicConfigs()
                    .withMotionMagicAcceleration(RotationsPerSecondPerSecond.of(2.5))
                    .withMotionMagicJerk(5.0))
            .withSlot0(new Slot0Configs().withKP(6.0).withKI(0.0).withKD(0.0).withKV(0.0));

    tryUntilOk(5, () -> turretMotor.getConfigurator().apply(config, 0.25));

    position = turretMotor.getPosition();
    appliedVolts = turretMotor.getMotorVoltage();
    current = turretMotor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, position, appliedVolts, current);
    ParentDevice.optimizeBusUtilizationForAll(turretMotor);

    cwLimitSwitch = new DigitalInput(cwLimitDio);
    ccwLimitSwitch = new DigitalInput(ccwLimitDio);
  }

  @Override
  public void updateInputs(TurretIO.TurretIOInputs inputs) {
    var status = BaseStatusSignal.refreshAll(position, appliedVolts, current);
    inputs.connected = connectedDebounce.calculate(status.isOK());
    inputs.position = position.getValue();
    inputs.appliedVolts = appliedVolts.getValue();
    inputs.currentAmps = current.getValue();

    inputs.cwLimit = !cwLimitSwitch.get(); // Switch is normally closed, so invert
    inputs.ccwLimit = !ccwLimitSwitch.get();

    // If ccwLimit and applited volts > 0 or cwLimit and appliedVolts < 0, stop motors
    if ((inputs.ccwLimit && inputs.appliedVolts.gt(Volts.zero()))
        || (inputs.cwLimit && inputs.appliedVolts.lt(Volts.zero()))) {
      stop();
    }
  }

  @Override
  public void setOpenLoop(double speed) {
    turretMotor.setControl(voltageRequest.withOutput(speed * 12.0));
  }

  @Override
  public void setPosition(Angle position) {
    turretMotor.setControl(motionMagic.withPosition(position));
  }

  @Override
  public void stop() {
    turretMotor.setControl(voltageRequest.withOutput(0.0));
  }
}
