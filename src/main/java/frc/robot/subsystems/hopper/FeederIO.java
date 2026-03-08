package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

/** IO interface for the hopper feeder motors and ball sensor. */
public interface FeederIO {
  @AutoLog
  public static class FeederIOInputs {
    public boolean connected = false;

    // Front feeder measurements
    public Voltage frontFeederAppliedVolts = Volts.of(0);
    public AngularVelocity frontFeederVelocity = RotationsPerSecond.of(0);
    public Current frontFeederCurrentAmps = Amps.of(0);

    // Back feeder measurements
    public Voltage backFeederAppliedVolts = Volts.of(0);
    public AngularVelocity backFeederVelocity = RotationsPerSecond.of(0);
    public Current backFeederCurrentAmps = Amps.of(0);

    // Ball sensor
    public boolean ballPresent = false;
  }

  /** Update the set of loggable inputs. */
  public default void updateInputs(FeederIOInputs inputs) {}

  /** Run the feeders open-loop. Positive moves balls forward into shooter, negative ejects. */
  public default void setFeederOpenLoop(double output) {}

  /** Stop the feeders. */
  public default void stop() {}
}
