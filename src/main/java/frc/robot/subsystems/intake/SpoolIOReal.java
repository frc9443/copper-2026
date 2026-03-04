package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.wpilibj.DigitalInput;

/** Real hardware implementation of {@link SpoolIO} using a REV Vortex (SparkFlex) device. */
public class SpoolIOReal implements SpoolIO {
  private static final double RETRACT_VOLTS = 6.0;

  private final SparkFlex motor;
  private final DigitalInput limitSwitch;
  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a Spool IO.
   *
   * @param canId CAN ID for the SparkFlex controlling the spool
   * @param dioPort RoboRIO DIO port for the fully-retracted limit switch
   */
  public SpoolIOReal(int canId, int dioPort) {
    motor = new SparkFlex(canId, MotorType.kBrushless);
    limitSwitch = new DigitalInput(dioPort);

    var config = new SparkFlexConfig();
    config.idleMode(IdleMode.kCoast);
    config.inverted(false);
    motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(SpoolIOInputs inputs) {
    inputs.connected = connectedDebounce.calculate(motor.getLastError() == REVLibError.kOk);
    inputs.fullyRetracted = limitSwitch.get();
    inputs.appliedVolts = Volts.of(motor.getAppliedOutput() * motor.getBusVoltage());
    inputs.currentAmps = Amps.of(motor.getOutputCurrent());

    // Safety: stop motor when limit switch triggers
    if (inputs.fullyRetracted) {
      motor.stopMotor();
    }
  }

  @Override
  public void extend() {
    motor.stopMotor(); // Coast mode - spring extends the intake
  }

  @Override
  public void retract() {
    motor.setVoltage(-RETRACT_VOLTS);
  }
}
