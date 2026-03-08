package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

/** IO interface for the hopper mechanism (drum + paired feeder belts + ball sensor). */
public interface HopperIO {
  @AutoLog
  public static class HopperIOInputs {
    public boolean connected = false;
    // Drum measurements
    public Voltage drumAppliedVolts = Volts.of(0);
    public AngularVelocity drumVelocity = RotationsPerSecond.of(0);
    public Current drumCurrentAmps = Amps.of(0);

    // Feeder (front/back) measurements
    public Voltage feederAppliedVolts = Volts.of(0);
    public AngularVelocity feederVelocity = RotationsPerSecond.of(0);
    public Current feederCurrentAmps = Amps.of(0);

    // Ball sensor
    public boolean ballPresent = false;
  }

  /** Update the set of loggable inputs. */
  public default void updateInputs(HopperIOInputs inputs) {}

  /** Run the drum open-loop. Positive spins inwards; negative outwards. */
  public default void setDrumOpenLoop(double output) {}

  /** Run the feeders open-loop. Positive moves balls forward into shooter, negative ejects. */
  public default void setFeederOpenLoop(double output) {}

  /** Stop both drum and feeders. */
  public default void stop() {}
}
