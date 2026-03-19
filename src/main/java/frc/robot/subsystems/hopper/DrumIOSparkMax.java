package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;

/** Real hardware implementation of {@link DrumIO} using a REV SparkFlex (NEO Vortex) device. */
public class DrumIOSparkMax implements DrumIO {
  private final SparkMax drumMotor;
  private final RelativeEncoder encoder;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a DrumIOReal.
   *
   * @param canId CAN ID for the SparkFlex controlling the drum (NEO Vortex)
   */
  public DrumIOSparkMax(int canId) {
    drumMotor = new SparkMax(canId, MotorType.kBrushless);
    encoder = drumMotor.getEncoder();

    var config = new SparkFlexConfig();
    config.idleMode(IdleMode.kCoast);
    config.inverted(false);
    drumMotor.configure(
        config, com.revrobotics.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void updateInputs(DrumIOInputs inputs) {
    inputs.connected = connectedDebounce.calculate(drumMotor.getLastError() == REVLibError.kOk);
    inputs.drumAppliedVolts = Volts.of(drumMotor.getAppliedOutput() * drumMotor.getBusVoltage());
    // encoder.getVelocity() returns RPM
    inputs.drumVelocity = RotationsPerSecond.of(encoder.getVelocity() / 60.0);
    inputs.drumCurrentAmps = Amps.of(drumMotor.getOutputCurrent());
  }

  @Override
  public void setDrumOpenLoop(double output) {
    // output is -1..1; set voltage proportionally
    if (Math.abs(output) > 0.01) {
      drumMotor.setVoltage(output * drumMotor.getBusVoltage());
    } else {
      drumMotor.stopMotor();
    }
  }

  @Override
  public void stop() {
    drumMotor.stopMotor();
  }
}
