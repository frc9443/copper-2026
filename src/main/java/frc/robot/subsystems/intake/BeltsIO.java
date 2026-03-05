// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

/** IO interface for the intake ingest belts (driven by two motors). */
public interface BeltsIO {
  @AutoLog
  public static class BeltsIOInputs {
    public boolean connected = false;
    public Voltage outerAppliedVolts = Volts.of(0);
    public AngularVelocity outerVelocity = RotationsPerSecond.of(0);
    public Current outerCurrentAmps = Amps.of(0);
    public Voltage innerAppliedVolts = Volts.of(0);
    public AngularVelocity innerVelocity = RotationsPerSecond.of(0);
    public Current innerCurrentAmps = Amps.of(0);
  }

  /** Update the set of loggable inputs. */
  public default void updateInputs(BeltsIOInputs inputs) {}

  /** Run the belts open-loop. Positive ingests, negative spits. */
  public default void setOpenLoop(double outerSpeed, double innerSpeed) {}

  /** Stop the belts. */
  public default void stop() {}
}
