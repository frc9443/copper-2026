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
    public static final int kSpoolCanId = 31;

    // CAN bus name for belt motors (TBD -- update when wiring is confirmed)
    public static final CANBus kIntakeCanbus = CANBus.roboRIO();

    // RoboRIO DIO port for the spool fully-retracted limit switch (TBD)
    public static final int kSpoolRetractLimitSwitchDioPort = 0;

    // RoboRIO DIO port for the spool fully-extended limit switch (TBD)
    public static final int kSpoolExtendedLimitSwitchDioPort = 1;
    // Default tunable speed for intake belts (0..1)
    public static final double kIngestDefaultSpeed = 0.6;
  }

  public static final class HopperConstants {
    // CAN IDs (placeholders - update to match wiring)
    public static final int kDrumCanId = 30; // Kraken X44 (replace with proper driver if available)
    public static final int kFeedFrontCanId = 21; // REV NEO front feeder
    public static final int kFeedBackCanId = 40; // REV NEO back feeder

    // LaserCAN sensor id (placeholder)
    public static final int kLaserCanId = 39;

    // CAN bus for hopper devices (TBD, update if using a CANivore/CANivore bus)
    public static final CANBus kHopperCanbus = CANBus.roboRIO();

    // Default tunable speeds (0..1). These are used as NetworkTables/AdvantageKit defaults.
    public static final double kDrumDefaultSpeed = 0.6;
    public static final double kFeederDefaultSpeed = 0.6;
    public static final Distance kBallPresentThreshold =
        Inches.of(1.0); // Placeholder threshold for ball presence (update based on testing)
  }

  public static final class ShooterConstants {
    // CAN IDs for shooter tilt motors (TalonFXS Minion-style)
    public static final int kTiltLeftCanId = 41; // placeholder, update with wiring
    public static final int kTiltRightCanId = 42; // placeholder, update with wiring

    // CAN IDs for flywheel motors (Kraken X44 / TalonFX)
    public static final int kFlyOuterCanId = 43; // placeholder
    public static final int kFlyInnerCanId = 44; // placeholder

    // CAN ID for turret Kraken X44 (TalonFX)
    public static final int kTurretCanId = 45; // placeholder

    // RoboRIO DIO ports for turret left and right limit switches (as provided)
    public static final int kTurretLeftLimitDio = 3;
    public static final int kTurretRightLimitDio = 5;

    // RoboRIO DIO ports for tilt upper and lower limit switches (TBD)
    public static final int kTiltUpperLimitDio = 8;
    public static final int kTiltLowerLimitDio = 9;
  }
}
