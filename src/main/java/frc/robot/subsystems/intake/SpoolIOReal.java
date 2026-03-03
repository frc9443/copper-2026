package frc.robot.subsystems.intake;

import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;

/** Real hardware implementation of {@link SpoolIO} using REV Spark Max. */
public class SpoolIOReal implements SpoolIO {
  private final SparkMax motor;
  private double lastOutput = 0.0;

  /**
   * Create a Spool IO.
   *
   * @param canId CAN ID for the SPARK MAX controlling the spool.
   */
  public SpoolIOReal(int canId) {
    // Use the SparkLowLevel MotorType enum to construct a SparkMax for a brushless motor.
    motor = new SparkMax(canId, MotorType.kBrushless);
  }

  @Override
  public void updateInputs(SpoolIOInputs inputs) {
    inputs.connected = true;
    // SparkMax API provides get() for last set value
    try {
      lastOutput = motor.get();
    } catch (Throwable t) {
      // If API differs, keep lastOutput as last commanded value
    }
    inputs.appliedVolts = lastOutput * 12.0;
  }

  @Override
  public void setOpenLoop(double output) {
    lastOutput = Math.max(-1.0, Math.min(1.0, output));
    motor.set(lastOutput);
  }

  @Override
  public void stop() {
    lastOutput = 0.0;
    motor.stopMotor();
  }
}
