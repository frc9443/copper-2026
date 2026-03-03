// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;

/** IO interface for the intake ingest belts (driven by two motors). */
public interface BeltsIO {
  @AutoLog
  public static class BeltsIOInputs {
    public boolean connected = false;
    public double appliedVolts = 0.0;
    public double velocity = 0.0; // arbitrary units
    public double currentAmps = 0.0;
  }

  /** Update the set of loggable inputs. */
  public default void updateInputs(BeltsIOInputs inputs) {}

  /** Run the belts open-loop. Positive ingests, negative spits. */
  public default void setOpenLoop(double output) {}

  /** Stop the belts. */
  public default void stop() {}
}
