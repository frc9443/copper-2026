package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Intake subsystem controlling retract spool and ingest belts. */
public class Intake extends SubsystemBase {
  private final SpoolIO spoolIO;
  private final BeltsIO beltsIO;
  private final SpoolIOInputsAutoLogged spoolInputs = new SpoolIOInputsAutoLogged();
  private final BeltsIOInputsAutoLogged beltsInputs = new BeltsIOInputsAutoLogged();

  public Intake(SpoolIO spoolIO, BeltsIO beltsIO) {
    this.spoolIO = spoolIO;
    this.beltsIO = beltsIO;
  }

  @Override
  public void periodic() {
    spoolIO.updateInputs(spoolInputs);
    beltsIO.updateInputs(beltsInputs);
    Logger.processInputs("Intake/Spool", spoolInputs);
    Logger.processInputs("Intake/Belts", beltsInputs);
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
    if (!spoolInputs.fullyExtended) {
      beltsIO.stop();
      return;
    }
    beltsIO.setOpenLoop(outerSpeed, innerSpeed);
  }

  /** Run the ingest belts at the same speed. Will not run if the intake is fully retracted. */
  public void ingest(double speed) {
    ingest(speed, speed);
  }

  /** Stop belts and halt any active spool movement, holding position in brake mode. */
  public void stop() {
    beltsIO.stop();
    spoolIO.stop();
  }
}
