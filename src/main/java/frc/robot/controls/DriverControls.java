package frc.robot.controls;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.commands.DriveCommands;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.vision.Vision;

/** Encapsulates driver controller and its button bindings. */
public class DriverControls {
  private final CommandXboxController controller;

  public DriverControls() {
    controller = new CommandXboxController(0);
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
            () -> -controller.getRightX()));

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
                            new edu.wpi.first.math.geometry.Pose2d(
                                drive.getPose().getTranslation(), Rotation2d.kZero)),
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

    // Intake controls: triggers control intake belts (right = ingest, left = out)
    // We'll set a default command on the intake to continuously read trigger axes.
    intake.setDefaultCommand(
        new RunCommand(
            () -> {
              double left = controller.getLeftTriggerAxis();
              double right = controller.getRightTriggerAxis();
              // net speed: positive = ingest, negative = out
              double net = right - left;
              // deadzone
              if (Math.abs(net) < 0.05) {
                intake.stop();
              } else if (net > 0) {
                intake.extend();
              } else {
                intake.retract();
              }
            },
            intake));

    // Bumpers control intake belts: left bumper ingest (forward), right bumper expel (reverse)
    controller
        .leftBumper()
        .whileTrue(Commands.run(() -> intake.ingest(), intake))
        .onFalse(Commands.runOnce(() -> intake.stop(), intake));

    controller
        .rightBumper()
        .whileTrue(Commands.run(() -> intake.expel(), intake))
        .onFalse(Commands.runOnce(() -> intake.stop(), intake));
  }
}
