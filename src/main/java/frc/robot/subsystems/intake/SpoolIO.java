// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.intake;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import org.littletonrobotics.junction.AutoLog;

/** IO interface for the intake retract spool (driven by a single motor). */
public interface SpoolIO {
  @AutoLog
  public static class SpoolIOInputs {
    public boolean connected = false;
    public boolean fullyRetracted = false;
    public boolean fullyExtended = false;
    public Angle armPosition = Rotations.of(0);
    public Angle motorPosition = Rotations.of(0);
    public Voltage appliedVolts = Volts.of(0);
    public Current currentAmps = Amps.of(0);
  }

  /** Update the set of loggable inputs. */
  public default void updateInputs(SpoolIOInputs inputs) {}

  /**
   * Extend the intake by actively unspooling the motor at a controlled rate until the fully-
   * extended limit switch activates.
   */
  public default void extend() {}

  /**
   * Retract the intake by running the motor inward until the fully-retracted limit switch
   * activates.
   */
  public default void retract() {}

  /** Stop any active spool movement and hold position (brake mode). */
  public default void stop() {}
}
