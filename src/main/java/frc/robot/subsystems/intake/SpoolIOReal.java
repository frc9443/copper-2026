package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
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
  private final CANcoder armCoder;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);
  private final StatusSignal<Angle> armPosition;
  

  /**
   * Create a Spool IO.
   *
   * @param canId CAN ID for the SparkFlex controlling the spool
   * @param retractDioPort RoboRIO DIO port for the fully-retracted limit switch
   * @param extendDioPort RoboRIO DIO port for the fully-extended limit switch
   */
  public SpoolIOReal(int canId, int armCoderId) {
    motor = new SparkMax(canId, MotorType.kBrushless);
    encoder = motor.getEncoder();
    armCoder = new CANcoder(armCoderId);

    var config = new SparkFlexConfig();
    config.idleMode(IdleMode.kBrake);
    config.inverted(false);
    motor.configure(
        config, com.revrobotics.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    armPosition = armCoder.getPosition();

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, armPosition);
    ParentDevice.optimizeBusUtilizationForAll(armCoder);
  }

  @Override
  public void updateInputs(SpoolIOInputs inputs) {
    inputs.connected = connectedDebounce.calculate(motor.getLastError() == REVLibError.kOk);

    inputs.armPosition = armPosition.getValue();
    inputs.motorPosition = Rotations.of(encoder.getPosition());
    inputs.appliedVolts = Volts.of(motor.getAppliedOutput() * motor.getBusVoltage());
    inputs.currentAmps = Amps.of(motor.getOutputCurrent());
  }

  @Override
  public void extend() {
    motor.setVoltage(-EXTEND_VOLTS); // Actively unspool at a controlled rate
  }

  @Override
  public void retract() {
    motor.setVoltage(RETRACT_VOLTS);
  }

  @Override
  public void stop() {
    motor.stopMotor();
  }
}
