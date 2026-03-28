package frc.robot.subsystems.old_shooter;

import static edu.wpi.first.units.Units.Amps;
import static frc.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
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

  private final StatusSignal<Angle> position;
  private final StatusSignal<Voltage> appliedVolts;
  private final StatusSignal<Current> current;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  private final DigitalInput leftLimitSwitch;
  private final DigitalInput rightLimitSwitch;

  /**
   * Create a Turret IO.
   *
   * @param canId CAN ID for the Kraken X44 (TalonFX)
   * @param leftLimitDio RoboRIO DIO port for left limit switch (e.g., 3)
   * @param rightLimitDio RoboRIO DIO port for right limit switch (e.g., 5)
   */
  public TurretIOReal(int canId, int leftLimitDio, int rightLimitDio) {
    turretMotor = new TalonFX(canId);

    TalonFXConfiguration config =
        new TalonFXConfiguration()
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withSupplyCurrentLimit(Amps.of(35.0))
                    .withSupplyCurrentLimitEnable(true));

    tryUntilOk(5, () -> turretMotor.getConfigurator().apply(config, 0.25));

    position = turretMotor.getPosition();
    appliedVolts = turretMotor.getMotorVoltage();
    current = turretMotor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, position, appliedVolts, current);
    ParentDevice.optimizeBusUtilizationForAll(turretMotor);

    leftLimitSwitch = new DigitalInput(leftLimitDio);
    rightLimitSwitch = new DigitalInput(rightLimitDio);
  }

  @Override
  public void updateInputs(TurretIO.TurretIOInputs inputs) {
    var status = BaseStatusSignal.refreshAll(position, appliedVolts, current);
    inputs.connected = connectedDebounce.calculate(status.isOK());
    inputs.position = position.getValue();
    inputs.appliedVolts = appliedVolts.getValue();
    inputs.currentAmps = current.getValue();

    inputs.leftLimit = leftLimitSwitch.get();
    inputs.rightLimit =
        false; // rightLimitSwitch.get(); // Currently gearing, rightLimit is 10.5 radians from
    // leftLimit

    if (inputs.leftLimit || inputs.rightLimit) {
      turretMotor.setControl(voltageRequest.withOutput(0.0));
    }
  }

  @Override
  public void setOpenLoop(double speed) {
    turretMotor.setControl(voltageRequest.withOutput(speed * 12.0));
  }

  @Override
  public void stop() {
    turretMotor.setControl(voltageRequest.withOutput(0.0));
  }
}
