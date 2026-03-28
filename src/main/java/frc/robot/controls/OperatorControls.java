package frc.robot.controls;

import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.shooter.Shooter;

/**
 * Encapsulates operator controller and its button bindings.
 *
 * <p>Maps joystick axes and buttons to shooter/hopper actions.
 */
public class OperatorControls {
  private final Joystick controller;
  // Toggle state for the drum (button 5)
  private boolean drumEnabled = false;

  public OperatorControls() {
    // Operator joystick on USB port 1
    controller = new Joystick(1);
  }

  public Joystick getController() {
    return controller;
  }

  /**
   * Configure operator button bindings.
   *
   * <p>Behavior: - Button 1 (while held): shoot -> run hopper feeders and drum toward shooter -
   * Slider/throttle controls flywheel speed - X axis rotates turret (open-loop) - Y axis
   * rocks/tilts the turret (open-loop)
   */
  public void configureBindings(Shooter shooter, Hopper hopper) {
    // Default command on the shooter to continuously read joystick axes and throttle
    shooter.setDefaultCommand(
        // shooter
            // .resetTurret()
            // .andThen(
                new RunCommand(
                    () -> {
                      // Slider/throttle on joystick typically ranges -1..1; map to 0..1
                      double throttle = controller.getThrottle();
                      double flySpeed = (throttle + 1.0) / 2.0;
                      // Apply small deadzones for joystick axes
                      double turretX = controller.getX();
                      double turretY = controller.getY();
                      turretX = Math.abs(turretX) < 0.05 ? 0.0 : turretX;
                      turretY = Math.abs(turretY) < 0.05 ? 0.0 : turretY;

                      // Set flywheels (both outer and inner to same open-loop speed)
                      shooter.setFlywheelOpenLoop(flySpeed, flySpeed);

                      // X axis rotates turret, Y axis controls tilt/rock
                      shooter.setTurretOpenLoop(turretX / 3.0);
                      // Invert Y if necessary (positive should raise by convention)
                      shooter.setTiltOpenLoop(-turretY / 3.0);
                    },
                    shooter)));

    hopper.setDefaultCommand(Commands.runOnce(() -> hopper.stop(), hopper));
    // Button 1: while held, run feeder/drum toward shooter. Stop on release.
    JoystickButton shootButton = new JoystickButton(controller, 1);
    shootButton
        .whileTrue(
            Commands.run(
                () -> {
                  // Only run feeders while held; drum state is controlled by toggle (button 5)
                  hopper.feederForward();
                  hopper.drumOn();
                },
                hopper))
        .onFalse(
            Commands.runOnce(
                () -> {
                  hopper.feederStop();
                  hopper.drumOff();
                },
                hopper));

    // Button 5: toggle drum on/off each press
    // JoystickButton drumToggle = new JoystickButton(controller, 5);
    // drumToggle.onTrue(
    //     Commands.runOnce(
    //         () -> {
    //           drumEnabled = !drumEnabled;
    //           if (drumEnabled) {
    //             hopper.drumOn();
    //           } else {
    //             hopper.drumOff();
    //           }
    //         },
    //         hopper));
  }
}
