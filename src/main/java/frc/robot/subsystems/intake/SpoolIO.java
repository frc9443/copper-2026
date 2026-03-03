// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/** IO interface for the intake retract spool (driven by a single motor). */
public interface SpoolIO {
  @AutoLog
  public static class SpoolIOInputs {
    public boolean connected = false;
    public boolean extended = false; // whether the spool reports extended
    public double appliedVolts = 0.0;
    public double currentAmps = 0.0;
  }

  /** Update the set of loggable inputs. */
  public default void updateInputs(SpoolIOInputs inputs) {}

  /** Run the spool motor open-loop. Positive extends, negative retracts. */
  public default void setOpenLoop(double output) {}

  /** Stop the spool motor. */
  public default void stop() {}
}
