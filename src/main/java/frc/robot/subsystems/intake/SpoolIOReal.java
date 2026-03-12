package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DigitalInput;

/** Real hardware implementation of {@link SpoolIO} using a REV Vortex (SparkFlex) device. */
public class SpoolIOReal implements SpoolIO {
  /** Voltage applied to wind the spool in during retraction. */
  private static final double RETRACT_VOLTS = 6.0;

  /**
   * Voltage applied to slowly unspool during extension. Should be slightly less than the voltage
   * the spring would produce if unresisted, determined experimentally.
   */
  private static final double EXTEND_VOLTS = 3.0;

  private final SparkMax motor;
  private final RelativeEncoder encoder;
  private final DigitalInput retractLimitSwitch;
  private final DigitalInput extendLimitSwitch;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a Spool IO.
   *
   * @param canId CAN ID for the SparkFlex controlling the spool
   * @param retractDioPort RoboRIO DIO port for the fully-retracted limit switch
   * @param extendDioPort RoboRIO DIO port for the fully-extended limit switch
   */
  public SpoolIOReal(int canId, int retractDioPort, int extendDioPort) {
    motor = new SparkMax(canId, MotorType.kBrushless);
    encoder = motor.getEncoder();
    retractLimitSwitch = new DigitalInput(retractDioPort);
    extendLimitSwitch = new DigitalInput(extendDioPort);

    var config = new SparkFlexConfig();
    config.idleMode(IdleMode.kBrake);
    config.inverted(false);
    motor.configure(
        config, com.revrobotics.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(SpoolIOInputs inputs) {
    inputs.connected = connectedDebounce.calculate(motor.getLastError() == REVLibError.kOk);
    inputs.fullyRetracted = retractLimitSwitch.get();
    inputs.fullyExtended = extendLimitSwitch.get();
    inputs.spoolPosition = Rotations.of(encoder.getPosition());
    inputs.appliedVolts = Volts.of(motor.getAppliedOutput() * motor.getBusVoltage());
    inputs.currentAmps = Amps.of(motor.getOutputCurrent());

    // Safety: stop motor when either limit switch triggers
    if (inputs.fullyRetracted || inputs.fullyExtended) {
      motor.stopMotor();
    }
  }

  @Override
  public void extend() {
    if (extendLimitSwitch.get()) {
      motor.stopMotor();
    } else {
      motor.setVoltage(-EXTEND_VOLTS); // Actively unspool at a controlled rate
    }
  }

  @Override
  public void retract() {
    if (retractLimitSwitch.get()) {
      motor.stopMotor();
    } else {
      motor.setVoltage(RETRACT_VOLTS);
    }
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
