package frc.robot.subsystems.old_shooter;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

/** IO interface for the shooter turret (single Kraken X44 TalonFX). */
public interface TurretIO {
  @AutoLog
  public static class TurretIOInputs {
    public boolean connected = false;
    public Angle position = Rotations.of(0);
    public Voltage appliedVolts = Volts.of(0);
    public Current currentAmps = Amps.of(0);
    public boolean leftLimit = false;
    public boolean rightLimit = false;
  }

  public default void updateInputs(TurretIOInputs inputs) {}

  /** Spin turret open-loop. Positive rotates one direction. */
  public default void setOpenLoop(double speed) {}

  /** Stop turret motor. */
  public default void stop() {}
}
