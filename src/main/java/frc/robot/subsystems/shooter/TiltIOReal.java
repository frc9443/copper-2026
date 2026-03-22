package frc.robot.subsystems.shooter;

import static frc.robot.util.PhoenixUtil.tryUntilOk;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.signals.ForwardLimitValue;
import com.ctre.phoenix6.signals.ReverseLimitValue;
import com.ctre.phoenix6.configs.TalonFXSConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFXS;
import com.ctre.phoenix6.signals.AdvancedHallSupportValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorArrangementValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;

/** Real hardware implementation of {@link TiltIO} using Talon FXS (Minion) devices. */
public class TiltIOReal implements TiltIO {
  private final TalonFXS leftMotor;
  private final TalonFXS rightMotor;
  private final VoltageOut voltageRequest = new VoltageOut(0);

  private final StatusSignal<Angle> leftPosition;
  private final StatusSignal<Voltage> leftAppliedVolts;
  private final StatusSignal<Current> leftCurrent;
  private final StatusSignal<Angle> rightPosition;
  private final StatusSignal<Voltage> rightAppliedVolts;
  private final StatusSignal<Current> rightCurrent;

  // Hardware limit switch signals (from left TalonFXS Gadgeteer port)
  private final StatusSignal<ForwardLimitValue> leftFwdLimit;
  private final StatusSignal<ReverseLimitValue> leftRevLimit;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a Tilt IO.
   *
   * @param leftCanId CAN ID for left tilt motor
   * @param rightCanId CAN ID for right tilt motor
   * @param upperLimitDio RoboRIO DIO port for upper limit switch
   * @param lowerLimitDio RoboRIO DIO port for lower limit switch
   */
  public TiltIOReal(int leftCanId, int rightCanId, int upperLimitDio, int lowerLimitDio) {
    leftMotor = new TalonFXS(leftCanId);
    rightMotor = new TalonFXS(rightCanId);

    TalonFXSConfiguration config = new TalonFXSConfiguration();
    config.MotorOutput.NeutralMode = NeutralModeValue.Brake;
    config.Commutation.MotorArrangement = MotorArrangementValue.Minion_JST;
    config.Commutation.AdvancedHallSupport = AdvancedHallSupportValue.Enabled;
    config.CurrentLimits.SupplyCurrentLimit = 40.0;
    config.CurrentLimits.SupplyCurrentLimitEnable = true;

    // Enable hardware limit switches on left TalonFXS (Gadgeteer port)
    config.HardwareLimitSwitch.ForwardLimitEnable = true;
    config.HardwareLimitSwitch.ReverseLimitEnable = true;

    config.MotorOutput.Inverted = InvertedValue.Clockwise_Positive;
    tryUntilOk(5, () -> leftMotor.getConfigurator().apply(config, 0.25));
    config.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    tryUntilOk(5, () -> rightMotor.getConfigurator().apply(config, 0.25));

    leftPosition = leftMotor.getPosition();
    leftAppliedVolts = leftMotor.getMotorVoltage();
    leftCurrent = leftMotor.getStatorCurrent();
    rightPosition = rightMotor.getPosition();
    rightAppliedVolts = rightMotor.getMotorVoltage();
    rightCurrent = rightMotor.getStatorCurrent();

    // Get hardware limit switch signals from left TalonFXS
    leftFwdLimit = leftMotor.getForwardLimit();
    leftRevLimit = leftMotor.getReverseLimit();

    BaseStatusSignal.setUpdateFrequencyForAll(
        50.0,
        leftPosition,
        leftAppliedVolts,
        leftCurrent,
        rightPosition,
        rightAppliedVolts,
        rightCurrent,
        leftFwdLimit,
        leftRevLimit);
    ParentDevice.optimizeBusUtilizationForAll(leftMotor, rightMotor);
  }

  @Override
  public void updateInputs(TiltIO.TiltIOInputs inputs) {
    var leftStatus = BaseStatusSignal.refreshAll(leftPosition, leftAppliedVolts, leftCurrent, leftFwdLimit, leftRevLimit);
    var rightStatus = BaseStatusSignal.refreshAll(rightPosition, rightAppliedVolts, rightCurrent);
    inputs.connected = connectedDebounce.calculate(leftStatus.isOK() && rightStatus.isOK());
    inputs.leftPosition = leftPosition.getValue();
    inputs.leftAppliedVolts = leftAppliedVolts.getValue();
    inputs.leftCurrentAmps = leftCurrent.getValue();
    inputs.rightPosition = rightPosition.getValue();
    inputs.rightAppliedVolts = rightAppliedVolts.getValue();
    inputs.rightCurrentAmps = rightCurrent.getValue();

    // Read hardware limit switches from left TalonFXS (true when pressed)
    inputs.upperLimit = leftFwdLimit.getValue() == ForwardLimitValue.Open;
    inputs.lowerLimit = leftRevLimit.getValue() == ReverseLimitValue.Open;

    // Safety: block motion in the direction of the active limit
    // (positive = up/forward, negative = down/reverse)
    // If a limit is hit and the applied voltage is trying to drive further into the limit, stop motors
    if ((inputs.upperLimit && inputs.leftAppliedVolts.gt(edu.wpi.first.units.Units.Volts.of(0))) ||
        (inputs.lowerLimit && inputs.leftAppliedVolts.lt(edu.wpi.first.units.Units.Volts.of(0)))) {
      stop();
    }
  }

  @Override
  public void setOpenLoop(double speed) {
    // Block motion in direction of active limit
    if ((speed > 0 && leftFwdLimit.getValue() == ForwardLimitValue.Open) ||
        (speed < 0 && leftRevLimit.getValue() == ReverseLimitValue.Open)) {
      stop();
    } else {
      leftMotor.setControl(voltageRequest.withOutput(speed * 12.0));
      rightMotor.setControl(voltageRequest.withOutput(speed * 12.0));
    }
  }

  @Override
  public void stop() {
      leftMotor.stopMotor();
      rightMotor.stopMotor();
  }
}
