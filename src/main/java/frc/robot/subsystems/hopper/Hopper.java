package frc.robot.subsystems.hopper;

import frc.robot.util.LoggedTunableNumber;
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

  // Tunable numbers for drum and feeder speeds
  private static final LoggedTunableNumber kDrumSpeed =
    new LoggedTunableNumber("Hopper/DrumSpeed", Constants.HopperConstants.kDrumDefaultSpeed);
  private static final LoggedTunableNumber kFeederSpeed =
    new LoggedTunableNumber("Hopper/FeederSpeed", Constants.HopperConstants.kFeederDefaultSpeed);

  public Hopper(DrumIO drumIO, FeederIO feederIO) {
    this.drumIO = drumIO;
    this.feederIO = feederIO;
  // No NetworkTables setup needed; tunable numbers are handled by AdvantageKit
  }

  @Override
  public void periodic() {
  drumIO.updateInputs(drumInputs);
  feederIO.updateInputs(feederInputs);
  Logger.processInputs("Hopper/Drum", drumInputs);
  Logger.processInputs("Hopper/Feeder", feederInputs);
  }

  /** Turn the drum on at the configured tunable speed. */
  public void drumOn() {
  drumIO.setDrumOpenLoop(kDrumSpeed.get());
  }

  /** Turn the drum off. */
  public void drumOff() {
    drumIO.setDrumOpenLoop(0.0);
  }

  /** Run feeders forward (toward shooter) at matched tunable speed. */
  public void feederForward() {
  feederIO.setFeederOpenLoop(kFeederSpeed.get());
  }

  /** Run feeders in reverse (spit) at matched tunable speed. */
  public void feederReverse() {
  feederIO.setFeederOpenLoop(-kFeederSpeed.get());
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
    return kDrumSpeed.get();
  }

  @AutoLogOutput(key = "Hopper/Tunable/FeederSpeed")
  public double getTunableFeederSpeed() {
    return kFeederSpeed.get();
  }
}
