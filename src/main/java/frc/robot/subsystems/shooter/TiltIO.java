package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

/** IO interface for the shooter tilt (driven by two motors). */
public interface TiltIO {
  @AutoLog
  public static class TiltIOInputs {
    public boolean connected = false;
    public Angle leftPosition = Rotations.of(0);
    public Voltage leftAppliedVolts = Volts.of(0);
    public Current leftCurrentAmps = Amps.of(0);
    public Angle rightPosition = Rotations.of(0);
    public Voltage rightAppliedVolts = Volts.of(0);
    public Current rightCurrentAmps = Amps.of(0);
    public boolean upperLimit = false;
    public boolean lowerLimit = false;
  }

  /** Update loggable inputs. */
  public default void updateInputs(TiltIOInputs inputs) {}

  /** Run tilt motors open-loop. Positive raises, negative lowers. */
  public default void setOpenLoop(double speed) {}

  /** Set tilt position using closed-loop control. */
  public default void setPosition(Angle position) {}

  /** Stop tilt motors. */
  public default void stop() {}
}
