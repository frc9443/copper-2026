package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Amps;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static frc.robot.util.PhoenixUtil.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

/** Real hardware implementation of {@link FlywheelIO} using CTRE TalonFX (Kraken X44) devices. */
public class FlywheelIOReal implements FlywheelIO {
  private final TalonFX outerMotor;
  private final TalonFX innerMotor;
  private final VoltageOut voltageRequest = new VoltageOut(0);
  private final MotionMagicVelocityVoltage outerVelocityRequest;
  private final MotionMagicVelocityVoltage innerVelocityRequest;

  private final StatusSignal<AngularVelocity> outerVelocity;
  private final StatusSignal<Voltage> outerAppliedVolts;
  private final StatusSignal<Current> outerCurrent;
  private final StatusSignal<AngularVelocity> innerVelocity;
  private final StatusSignal<Voltage> innerAppliedVolts;
  private final StatusSignal<Current> innerCurrent;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a Flywheel IO.
   *
   * @param outerCanId CAN ID for the outer flywheel motor
   * @param innerCanId CAN ID for the inner flywheel motor
   */
  public FlywheelIOReal(int outerCanId, int innerCanId) {

    outerMotor = new TalonFX(outerCanId);
    innerMotor = new TalonFX(innerCanId);

    var config =
        new com.ctre.phoenix6.configs.TalonFXConfiguration()
            .withMotorOutput(new MotorOutputConfigs().withNeutralMode(NeutralModeValue.Coast))
            .withCurrentLimits(
                new CurrentLimitsConfigs()
                    .withSupplyCurrentLimit(Amps.of(30.0))
                    .withSupplyCurrentLimitEnable(true))
            .withMotionMagic(
                new com.ctre.phoenix6.configs.MotionMagicConfigs()
                    .withMotionMagicAcceleration(
                        edu.wpi.first.units.Units.RotationsPerSecondPerSecond.of(10.0))
                    .withMotionMagicJerk(20.0))
            .withSlot0(
                new com.ctre.phoenix6.configs.Slot0Configs()
                    .withKP(6.0)
                    .withKI(0.0)
                    .withKD(0.0)
                    .withKV(0.0));

    tryUntilOk(5, () -> outerMotor.getConfigurator().apply(config, 0.25));
    tryUntilOk(5, () -> innerMotor.getConfigurator().apply(config, 0.25));

    // Use a default max velocity for initialization; can be tuned as needed
    outerVelocityRequest = new MotionMagicVelocityVoltage(RotationsPerSecond.of(0));
    innerVelocityRequest = new MotionMagicVelocityVoltage(RotationsPerSecond.of(0));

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
  public void updateInputs(FlywheelIO.FlywheelIOInputs inputs) {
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
    outerMotor.setControl(voltageRequest.withOutput(outerSpeed * -4.0));
    innerMotor.setControl(voltageRequest.withOutput(innerSpeed * -4.0));
  }

  /**
   * Set flywheel velocities using MotionMagicVelocityVoltage (closed-loop velocity control).
   */
  @Override
  public void setVelocity(AngularVelocity outerVelocity, AngularVelocity innerVelocity) {
    outerMotor.setControl(outerVelocityRequest.withVelocity(outerVelocity));
    innerMotor.setControl(innerVelocityRequest.withVelocity(innerVelocity));
  }

  @Override
  public void stop() {
    outerMotor.setControl(voltageRequest.withOutput(0.0));
    innerMotor.setControl(voltageRequest.withOutput(0.0));
  }
}
