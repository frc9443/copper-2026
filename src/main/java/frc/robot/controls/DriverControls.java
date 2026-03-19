package frc.robot.controls;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.vision.Vision;

/** Encapsulates driver controller and its button bindings. */
public class DriverControls {
  private final CommandXboxController controller;
  private boolean fieldRelative;

  public DriverControls() {
    controller = new CommandXboxController(0);
    fieldRelative = true;
  }

  public CommandXboxController getController() {
    return controller;
  }

  /**
   * Configure button bindings that require subsystems. This moves driver-specific mappings out of
   * RobotContainer.
   */
  public void configureBindings(Drive drive, Vision vision, Intake intake) {
    // Default command, normal field-relative drive
    drive.setDefaultCommand(
        DriveCommands.joystickDrive(
            drive,
            () -> -controller.getLeftY(),
            () -> -controller.getLeftX(),
            () -> -controller.getRightX(),
            () -> fieldRelative));

    controller
        .povUp()
        .onTrue(
            Commands.runOnce(
                () -> {
                  fieldRelative = true;
                }));
    controller
        .povDown()
        .onTrue(
            Commands.runOnce(
                () -> {
                  fieldRelative = false;
                }));
    // Lock to 0° when A button is held
    controller
        .a()
        .whileTrue(
            DriveCommands.joystickDriveAtAngle(
                drive,
                () -> -controller.getLeftY(),
                () -> -controller.getLeftX(),
                () -> Rotation2d.kZero));

    // Switch to X pattern when X button is pressed
    controller.x().onTrue(Commands.runOnce(drive::stopWithX, drive));

    // Reset gyro to 0° when B button is pressed
    controller
        .b()
        .onTrue(
            Commands.runOnce(
                    () ->
                        drive.setPose(
                            new Pose2d(drive.getPose().getTranslation(), Rotation2d.kZero)),
                    drive)
                .ignoringDisable(true));

    // Auto aim command example
    @SuppressWarnings("resource")
    PIDController aimController = new PIDController(0.2, 0.0, 0.0);
    aimController.enableContinuousInput(-Math.PI, Math.PI);
    controller
        .y()
        .whileTrue(
            Commands.startRun(
                () -> {
                  aimController.reset();
                },
                () -> {
                  vision.getTargetX(0);
                  // drive.run(0.0, aimController.calculate(vision.getTargetX(0).getRadians()));
                },
                drive));

    // We'll set a default command on the intake to ingest only when fully extended
    intake.setDefaultCommand(
        Commands.repeatingSequence(
            intake
                .ingest()
                .onlyWhile(() -> intake.isExtended())
                .andThen(Commands.waitUntil(() -> intake.isExtended()))));

    // Intake controls: triggers control intake spool (right = extend, left = retract)
    controller.leftTrigger().whileTrue(intake.retract());
    controller.rightTrigger().whileTrue(intake.extend());

    // Bumpers control intake belts: left bumper ingest (forward), right bumper expel (reverse)
    controller.leftBumper().whileTrue(intake.ingest());
    controller.rightBumper().whileTrue(intake.expel());
  }
}
