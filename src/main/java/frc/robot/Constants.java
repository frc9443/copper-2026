// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static edu.wpi.first.units.Units.Inches;

import com.ctre.phoenix6.CANBus;
import edu.wpi.first.units.measure.Distance;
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

  public static final class HopperConstants {
    // CAN IDs (placeholders - update to match wiring)
    public static final int kDrumCanId = 30; // Kraken X44 (replace with proper driver if available)
    public static final int kFeedFrontCanId = 31; // REV NEO front feeder
    public static final int kFeedBackCanId = 32; // REV NEO back feeder

    // LaserCAN sensor id (placeholder)
    public static final int kLaserCanId = 40;

    // CAN bus for hopper devices (TBD, update if using a CANivore/CANivore bus)
    public static final CANBus kHopperCanbus = CANBus.roboRIO();

    // Default tunable speeds (0..1). These are used as NetworkTables/AdvantageKit defaults.
    public static final double kDrumDefaultSpeed = 0.6;
    public static final double kFeederDefaultSpeed = 0.6;
    public static final Distance kBallPresentThreshold =
        Inches.of(1.0); // Placeholder threshold for ball presence (update based on testing)
  }
}
