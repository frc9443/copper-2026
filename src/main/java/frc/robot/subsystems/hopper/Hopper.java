package frc.robot.subsystems.hopper;

import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Subsystem for the hopper mechanism: drum + feeders + ball sensor. */
public class Hopper extends SubsystemBase {
  private final DrumIO drumIO;
  private final FeederIO feederIO;
  private final DrumIOInputsAutoLogged drumInputs = new DrumIOInputsAutoLogged();
  private final FeederIOInputsAutoLogged feederInputs = new FeederIOInputsAutoLogged();

  // NetworkTable entries for tunable speeds (AdvantageKit / NetworkTables)
  private final NetworkTableEntry drumSpeedEntry;
  private final NetworkTableEntry feederSpeedEntry;

  // Cached tunable values
  private volatile double drumSpeed;
  private volatile double feederSpeed;

  public Hopper(DrumIO drumIO, FeederIO feederIO) {
    this.drumIO = drumIO;
    this.feederIO = feederIO;
    var nt = NetworkTableInstance.getDefault().getTable("Tuning").getSubTable("Hopper");
    drumSpeedEntry = nt.getEntry("DrumSpeed");
    feederSpeedEntry = nt.getEntry("FeederSpeed");

    // Initialize network table entries with defaults from Constants
    drumSpeedEntry.setDouble(Constants.HopperConstants.kDrumDefaultSpeed);
    feederSpeedEntry.setDouble(Constants.HopperConstants.kFeederDefaultSpeed);

    // Initialize cached values
    drumSpeed = drumSpeedEntry.getDouble(Constants.HopperConstants.kDrumDefaultSpeed);
    feederSpeed = feederSpeedEntry.getDouble(Constants.HopperConstants.kFeederDefaultSpeed);
  }

  @Override
  public void periodic() {
    // Update inputs and read tunable speeds from NetworkTables
    drumIO.updateInputs(drumInputs);
    feederIO.updateInputs(feederInputs);
    Logger.processInputs("Hopper/Drum", drumInputs);
    Logger.processInputs("Hopper/Feeder", feederInputs);
    drumSpeed = drumSpeedEntry.getDouble(Constants.HopperConstants.kDrumDefaultSpeed);
    feederSpeed = feederSpeedEntry.getDouble(Constants.HopperConstants.kFeederDefaultSpeed);
  }

  /** Turn the drum on at the configured tunable speed. */
  public void drumOn() {
    drumIO.setDrumOpenLoop(drumSpeed);
  }

  /** Turn the drum off. */
  public void drumOff() {
    drumIO.setDrumOpenLoop(0.0);
  }

  /** Run feeders forward (toward shooter) at matched tunable speed. */
  public void feederForward() {
    feederIO.setFeederOpenLoop(feederSpeed);
  }

  /** Run feeders in reverse (spit) at matched tunable speed. */
  public void feederReverse() {
    feederIO.setFeederOpenLoop(-feederSpeed);
  }

  /** Stop feeders (and optionally drum). */
  public void feederStop() {
    feederIO.setFeederOpenLoop(0.0);
  }

  /** Stop all motion in the hopper. */
  public void stop() {
    drumIO.stop();
    feederIO.stop();
  }

  /** Returns true if the hopper's laser sensor detects a ball at the feeder. */
  @AutoLogOutput
  public boolean hasBall() {
    return feederInputs.ballPresent;
  }

  // Access to raw inputs for logging/tests
  public DrumIO.DrumIOInputs getDrumInputs() {
    return drumInputs;
  }

  public FeederIO.FeederIOInputs getFeederInputs() {
    return feederInputs;
  }

  // Expose current tunable values for tests/logging
  @AutoLogOutput(key = "Hopper/Tunable/DrumSpeed")
  public double getTunableDrumSpeed() {
    return drumSpeed;
  }

  @AutoLogOutput(key = "Hopper/Tunable/FeederSpeed")
  public double getTunableFeederSpeed() {
    return feederSpeed;
  }
}
