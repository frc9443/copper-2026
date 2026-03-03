package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;

/** Intake subsystem controlling retract spool and ingest belts. */
public class Intake extends SubsystemBase {
  private final SpoolIO spoolIO;
  private final BeltsIO beltsIO;
  private final SpoolIO.SpoolIOInputs spoolInputs = new SpoolIO.SpoolIOInputs();
  private final BeltsIO.BeltsIOInputs beltsInputs = new BeltsIO.BeltsIOInputs();

  public Intake(SpoolIO spoolIO, BeltsIO beltsIO) {
    this.spoolIO = spoolIO;
    this.beltsIO = beltsIO;
  }

  @Override
  public void periodic() {
    spoolIO.updateInputs(spoolInputs);
    beltsIO.updateInputs(beltsInputs);
  }

  /** Returns true when the intake is extended. */
  @AutoLogOutput
  public boolean isExtended() {
    return spoolInputs.extended;
  }

  /** Command the spool to extend (open-loop positive). */
  public void extend() {
    spoolIO.setOpenLoop(1.0);
  }

  /** Command the spool to retract (open-loop negative). */
  public void retract() {
    // Stop belts before retracting for safety
    beltsIO.stop();
    spoolIO.setOpenLoop(-1.0);
  }

  /** Run the ingest belts. Will not run if the intake is retracted. */
  public void ingest(double speed) {
    // Prevent ingest while retracted
    if (!spoolInputs.extended) {
      beltsIO.stop();
      return;
    }
    beltsIO.setOpenLoop(speed);
  }

  /** Stop belts and spool motors. */
  public void stop() {
    beltsIO.stop();
    spoolIO.stop();
  }
}
