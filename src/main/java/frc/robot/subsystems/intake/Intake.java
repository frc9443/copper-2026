package frc.robot.subsystems.intake;

import frc.robot.util.LoggedTunableNumber;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Intake subsystem controlling retract spool and ingest belts. */
public class Intake extends SubsystemBase {
  private final SpoolIO spoolIO;
  private final BeltsIO beltsIO;
  private final SpoolIOInputsAutoLogged spoolInputs = new SpoolIOInputsAutoLogged();
  private final BeltsIOInputsAutoLogged beltsInputs = new BeltsIOInputsAutoLogged();

  // Tunable number for ingest speed
  private static final LoggedTunableNumber kIngestSpeed =
      new LoggedTunableNumber("Intake/IngestSpeed", frc.robot.Constants.IntakeConstants.kIngestDefaultSpeed);

  public Intake(SpoolIO spoolIO, BeltsIO beltsIO) {
    this.spoolIO = spoolIO;
    this.beltsIO = beltsIO;
  // No NetworkTables setup needed; tunable number is handled by AdvantageKit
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

  @AutoLogOutput
  public boolean isRetracted() {
    return spoolInputs.fullyRetracted;
  }

  /** Command the spool to extend by actively unspooling at a controlled rate. */
  public Command extend() {
    return Commands.run(
            () -> {
              spoolIO.extend();
            },
            this)
        .until(() -> spoolInputs.fullyExtended)
        .finallyDo(
            () -> {
              spoolIO.stop();
            });
  }

  /** Command the spool to retract (motor reels in until limit switch activates). */
  public Command retract() {
    // Stop belts before retracting for safety
    return Commands.runOnce(() -> beltsIO.stop(), this)
        .andThen(
            Commands.run(() -> spoolIO.retract(), this)
                .until(() -> spoolInputs.fullyRetracted)
                .finallyDo(() -> spoolIO.stop()));
  }

  /** Run the ingest belts at independent speeds. Will not run if the intake is fully retracted. */
  public void ingest(double outerSpeed, double innerSpeed) {
    if (spoolInputs.fullyRetracted) {
      beltsIO.stop();
    } else {
      beltsIO.setOpenLoop(outerSpeed, innerSpeed);
    }
  }

  /** Run the ingest belts at the same speed. Will not run if the intake is fully retracted. */
  public void ingest(double speed) {
    ingest(speed, speed);
  }

  /** Run the ingest belts at the configured tunable speed (forward) using no-arg overload. */
  public Command ingest() {
  return Commands.run(() -> ingest(kIngestSpeed.get()), this).finallyDo(() -> stop());
  }

  /** Expel balls at the configured tunable speed (reverse). */
  public Command expel() {
  return Commands.run(() -> ingest(-kIngestSpeed.get()), this).finallyDo(() -> stop());
  }

  /** Stop belts and halt any active spool movement, holding position in brake mode. */
  public void stop() {
    beltsIO.stop();
    spoolIO.stop();
  }

  /** Expose the current tunable ingest speed for logging/tests */
  @AutoLogOutput(key = "Intake/Tunable/IngestSpeed")
  public double getTunableIngestSpeed() {
    return kIngestSpeed.get();
  }
}
