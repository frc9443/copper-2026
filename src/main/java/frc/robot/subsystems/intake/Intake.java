package frc.robot.subsystems.intake;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.util.LoggedTunableNumber;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;

/** Intake subsystem controlling retract arm and ingest belts. */
public class Intake extends SubsystemBase {
  private final ArmIO armIO;
  private final BeltsIO beltsIO;
  private final ArmIOInputsAutoLogged armInputs = new ArmIOInputsAutoLogged();
  private final BeltsIOInputsAutoLogged beltsInputs = new BeltsIOInputsAutoLogged();

  // Tunable number for ingest speed
  private static final LoggedTunableNumber kIngestSpeed =
      new LoggedTunableNumber(
          "Intake/IngestSpeed", frc.robot.Constants.IntakeConstants.kIngestDefaultSpeed);

  public Intake(ArmIO armIO, BeltsIO beltsIO) {
    this.armIO = armIO;
    this.beltsIO = beltsIO;
  }

  @Override
  public void periodic() {
    armIO.updateInputs(armInputs);
    beltsIO.updateInputs(beltsInputs);
    Logger.processInputs("Intake/Arm", armInputs);
    Logger.processInputs("Intake/Belts", beltsInputs);
  }

  /** Returns true when the intake is fully extended (confirmed by the extended limit switch). */
  @AutoLogOutput
  public boolean isExtended() {
    return armInputs.fullyExtended;
  }

  @AutoLogOutput
  public boolean isRetracted() {
    return armInputs.fullyRetracted;
  }

  /** Command the arm to extend by actively moving at a controlled rate. */
  public Command extend() {
    return Commands.run(
            () -> {
              armIO.extend();
            },
            this)
        .until(() -> armInputs.fullyExtended)
        .finallyDo(
            () -> {
              armIO.stop();
            });
  }

  /** Command the spool to retract (motor reels in until limit switch activates). */
  public Command retract() {
    // Stop belts before retracting for safety
    return Commands.runOnce(() -> beltsIO.stop(), this)
        .andThen(
            Commands.run(() -> armIO.retract(), this)
                .until(() -> armInputs.fullyRetracted)
                .finallyDo(() -> armIO.stop()));
  }

  /** Run the ingest belts at independent speeds. Will not run if the intake is fully retracted. */
  public void ingest(double outerSpeed, double innerSpeed) {
    if (armInputs.fullyRetracted) {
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
    armIO.stop();
  }

  /** Expose the current tunable ingest speed for logging/tests */
  @AutoLogOutput(key = "Intake/Tunable/IngestSpeed")
  public double getTunableIngestSpeed() {
    return kIngestSpeed.get();
  }
}
