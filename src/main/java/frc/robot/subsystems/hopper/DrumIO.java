package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

/** IO interface for the hopper drum motor. */
public interface DrumIO {
  @AutoLog
  public static class DrumIOInputs {
    public boolean connected = false;
    public Voltage drumAppliedVolts = Volts.of(0);
    public AngularVelocity drumVelocity = RotationsPerSecond.of(0);
    public Current drumCurrentAmps = Amps.of(0);
  }

  /** Update the set of loggable inputs. */
  public default void updateInputs(DrumIOInputs inputs) {}

  /** Run the drum open-loop. Positive spins inwards; negative outwards. */
  public default void setDrumOpenLoop(double output) {}

  /** Stop the drum. */
  public default void stop() {}
}
