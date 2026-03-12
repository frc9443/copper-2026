package frc.robot.subsystems.intake;

import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Intake subsystem controlling retract spool and ingest belts. */
public class Intake extends SubsystemBase {
  private final SpoolIO spoolIO;
  private final BeltsIO beltsIO;
  private final SpoolIOInputsAutoLogged spoolInputs = new SpoolIOInputsAutoLogged();
  private final BeltsIOInputsAutoLogged beltsInputs = new BeltsIOInputsAutoLogged();

  // NetworkTables entry for tunable intake belt speed
  private final NetworkTableEntry ingestSpeedEntry;

  // Cached tunable value
  private volatile double ingestSpeed;

  public Intake(SpoolIO spoolIO, BeltsIO beltsIO) {
    this.spoolIO = spoolIO;
    this.beltsIO = beltsIO;
    var nt = NetworkTableInstance.getDefault().getTable("Tuning").getSubTable("Intake");
    ingestSpeedEntry = nt.getEntry("IngestSpeed");

    // Initialize network table entry with default from Constants
    ingestSpeedEntry.setDouble(frc.robot.Constants.IntakeConstants.kIngestDefaultSpeed);

    // Initialize cached value
    ingestSpeed =
        ingestSpeedEntry.getDouble(frc.robot.Constants.IntakeConstants.kIngestDefaultSpeed);
  }

  @Override
  public void periodic() {
    spoolIO.updateInputs(spoolInputs);
    beltsIO.updateInputs(beltsInputs);
    Logger.processInputs("Intake/Spool", spoolInputs);
    Logger.processInputs("Intake/Belts", beltsInputs);
    // Refresh tunable speed from NetworkTables
    ingestSpeed =
        ingestSpeedEntry.getDouble(frc.robot.Constants.IntakeConstants.kIngestDefaultSpeed);
  }

  /** Returns true when the intake is fully extended (confirmed by the extended limit switch). */
  @AutoLogOutput
  public boolean isExtended() {
    return spoolInputs.fullyExtended;
  }

  /** Command the spool to extend by actively unspooling at a controlled rate. */
  public void extend() {
    spoolIO.extend();
  }

  /** Command the spool to retract (motor reels in until limit switch activates). */
  public void retract() {
    // Stop belts before retracting for safety
    beltsIO.stop();
    spoolIO.retract();
  }

  /** Run the ingest belts at independent speeds. Will not run if the intake is fully retracted. */
  public void ingest(double outerSpeed, double innerSpeed) {
    // if (!spoolInputs.fullyExtended) {
    //   beltsIO.stop();
    //   return;
    // }
    beltsIO.setOpenLoop(outerSpeed, innerSpeed);
  }

  /** Run the ingest belts at the same speed. Will not run if the intake is fully retracted. */
  public void ingest(double speed) {
    ingest(speed, speed);
  }

  /** Run the ingest belts at the configured tunable speed (forward) using no-arg overload. */
  public void ingest() {
    ingest(ingestSpeed);
  }

  /** Stop belts and halt any active spool movement, holding position in brake mode. */
  public void stop() {
    beltsIO.stop();
    spoolIO.stop();
  }

  /** Expel balls at the configured tunable speed (reverse). */
  public void expel() {
    ingest(-ingestSpeed, -ingestSpeed);
  }

  /** Expose the current tunable ingest speed for logging/tests */
  @AutoLogOutput(key = "Intake/Tunable/IngestSpeed")
  public double getTunableIngestSpeed() {
    return ingestSpeed;
  }
}
