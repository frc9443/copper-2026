package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

/** IO interface for the shooter flywheels (driven by two motors). */
public interface FlywheelIO {
  @AutoLog
  public static class FlywheelIOInputs {
    public boolean connected = false;
    public Voltage outerAppliedVolts = Volts.of(0);
    public AngularVelocity outerVelocity = RotationsPerSecond.of(0);
    public Current outerCurrentAmps = Amps.of(0);
    public Voltage innerAppliedVolts = Volts.of(0);
    public AngularVelocity innerVelocity = RotationsPerSecond.of(0);
    public Current innerCurrentAmps = Amps.of(0);
  }

  /** Update loggable inputs. */
  public default void updateInputs(FlywheelIOInputs inputs) {}

  /** Run flywheels open-loop. Positive spins forward. */
  public default void setOpenLoop(double outerSpeed, double innerSpeed) {}

  /** Set flywheel velocities */
  public default void setVelocity(AngularVelocity outerVelocity, AngularVelocity innerVelocity) {}

  /** Stop both flywheels. */
  public default void stop() {}
}
