// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final class IntakeConstants {
    // CAN IDs for belt motors (outer and inner)
    public static final int kOuterBeltCanId = 20;
    public static final int kInnerBeltCanId = 21;

    // CAN ID for the spool motor
    public static final int kSpoolCanId = 26;

    // CAN bus name for belt motors (TBD -- update when wiring is confirmed)
    public static final CANBus kIntakeCanbus = CANBus.roboRIO();

    // RoboRIO DIO port for the spool fully-retracted limit switch (TBD)
    public static final int kSpoolRetractLimitSwitchDioPort = 0;

    // RoboRIO DIO port for the spool fully-extended limit switch (TBD)
    public static final int kSpoolExtendedLimitSwitchDioPort = 1;
  }
}
