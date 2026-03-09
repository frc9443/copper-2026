// Copyright (c) 2021-2026 Littleton Robotics
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by a BSD
// license that can be found in the LICENSE file
// at the root directory of this project.

package frc.robot;

import static frc.robot.Constants.HopperConstants.*;
import static frc.robot.Constants.IntakeConstants.*;
import static frc.robot.Constants.ShooterConstants.*;
import static frc.robot.subsystems.vision.VisionConstants.*;

import com.pathplanner.lib.auto.AutoBuilder;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.GenericHID;
import edu.wpi.first.wpilibj.Joystick;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.JoystickButton;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.hopper.DrumIO;
import frc.robot.subsystems.hopper.DrumIOReal;
import frc.robot.subsystems.hopper.DrumIOSim;
import frc.robot.subsystems.hopper.FeederIO;
import frc.robot.subsystems.hopper.FeederIOReal;
import frc.robot.subsystems.hopper.FeederIOSim;
import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.intake.BeltsIO;
import frc.robot.subsystems.intake.BeltsIOReal;
import frc.robot.subsystems.intake.BeltsIOSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.intake.SpoolIO;
import frc.robot.subsystems.intake.SpoolIOReal;
import frc.robot.subsystems.intake.SpoolIOSim;
import frc.robot.subsystems.shooter.FlywheelIO;
import frc.robot.subsystems.shooter.FlywheelIOReal;
import frc.robot.subsystems.shooter.FlywheelIOSim;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.TiltIO;
import frc.robot.subsystems.shooter.TiltIOReal;
import frc.robot.subsystems.shooter.TiltIOSim;
import frc.robot.subsystems.shooter.TurretIO;
import frc.robot.subsystems.shooter.TurretIOReal;
import frc.robot.subsystems.shooter.TurretIOSim;
import frc.robot.subsystems.vision.Vision;
import frc.robot.subsystems.vision.VisionIO;
import frc.robot.subsystems.vision.VisionIOLimelight;
import frc.robot.subsystems.vision.VisionIOPhotonVisionSim;
import org.littletonrobotics.junction.networktables.LoggedDashboardChooser;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class RobotContainer {
  // Subsystems
  private final Drive drive;
  private final Vision vision;
  private final Intake intake;
  private final Hopper hopper;
  private final Shooter shooter;

  // Controller
  private final CommandXboxController controller = new CommandXboxController(0);
  // Operator joystick (for manipulator mechanisms: intake/hopper/shooter)
  // Button/axis indices use common Xbox-as-joystick mapping — adjust in Constants if needed.
  private final Joystick operatorJoystick = new Joystick(1);
  private final JoystickButton opA = new JoystickButton(operatorJoystick, 1);
  private final JoystickButton opB = new JoystickButton(operatorJoystick, 2);
  private final JoystickButton opX = new JoystickButton(operatorJoystick, 3);
  private final JoystickButton opY = new JoystickButton(operatorJoystick, 4);
  private final JoystickButton opLeftBumper = new JoystickButton(operatorJoystick, 5);
  private final JoystickButton opRightBumper = new JoystickButton(operatorJoystick, 6);
  private final JoystickButton opBack = new JoystickButton(operatorJoystick, 7);
  private final JoystickButton opStart = new JoystickButton(operatorJoystick, 8);
  private final JoystickButton opLeftStick = new JoystickButton(operatorJoystick, 9);
  private final JoystickButton opRightStick = new JoystickButton(operatorJoystick, 10);
  // Additional buttons on Logitech Extreme3D Pro: 11 and 12 (thumb/pinky paddles on some mappings)
  private final JoystickButton opBtn11 = new JoystickButton(operatorJoystick, 11);
  private final JoystickButton opBtn12 = new JoystickButton(operatorJoystick, 12);
  // Triggers represented as boolean triggers with axis threshold; axis indices may vary by device
  private final Trigger opLeftTrigger = new Trigger(() -> operatorJoystick.getRawAxis(2) > 0.2);
  private final Trigger opRightTrigger = new Trigger(() -> operatorJoystick.getRawAxis(3) > 0.2);

  // Dashboard inputs
  private final LoggedDashboardChooser<Command> autoChooser;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    switch (Constants.currentMode) {
      case REAL:
        // Real robot, instantiate hardware IO implementations
        // ModuleIOTalonFX is intended for modules with TalonFX drive, TalonFX turn, and
        // a CANcoder
        drive =
            new Drive(
                new GyroIOPigeon2(),
                new ModuleIOTalonFX(TunerConstants.FrontLeft),
                new ModuleIOTalonFX(TunerConstants.FrontRight),
                new ModuleIOTalonFX(TunerConstants.BackLeft),
                new ModuleIOTalonFX(TunerConstants.BackRight));

        // The ModuleIOTalonFXS implementation provides an example implementation for
        // TalonFXS controller connected to a CANdi with a PWM encoder. The
        // implementations
        // of ModuleIOTalonFX, ModuleIOTalonFXS, and ModuleIOSpark (from the Spark
        // swerve
        // template) can be freely intermixed to support alternative hardware
        // arrangements.
        // Please see the AdvantageKit template documentation for more information:
        // https://docs.advantagekit.org/getting-started/template-projects/talonfx-swerve-template#custom-module-implementations
        //
        // drive =
        // new Drive(
        // new GyroIOPigeon2(),
        // new ModuleIOTalonFXS(TunerConstants.FrontLeft),
        // new ModuleIOTalonFXS(TunerConstants.FrontRight),
        // new ModuleIOTalonFXS(TunerConstants.BackLeft),
        // new ModuleIOTalonFXS(TunerConstants.BackRight));
        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOLimelight(camera0Name, drive::getRotation),
                new VisionIOLimelight(camera1Name, drive::getRotation));
        // Intake: Kraken belts on CAN 20/21, Vortex spool on CAN 26 (DIO port TBD)
        intake =
            new Intake(
                new SpoolIOReal(
                    kSpoolCanId, kSpoolRetractLimitSwitchDioPort, kSpoolExtendedLimitSwitchDioPort),
                new BeltsIOReal(kOuterBeltCanId, kInnerBeltCanId, kIntakeCanbus));
        // Hopper: drum (Kraken X44), feeders (REV NEO front/back)
        hopper =
            new Hopper(
                new DrumIOReal(kDrumCanId, kHopperCanbus),
                new FeederIOReal(kFeedFrontCanId, kFeedBackCanId));
        // Shooter: tilt (TalonFXS x2), flywheels (TalonFX x2), turret (Kraken X44 TalonFX)
        shooter =
            new Shooter(
                new TiltIOReal(
                    kTiltLeftCanId, kTiltRightCanId, kTiltUpperLimitDio, kTiltLowerLimitDio),
                new FlywheelIOReal(kFlyOuterCanId, kFlyInnerCanId),
                new TurretIOReal(kTurretCanId, kTurretLeftLimitDio, kTurretRightLimitDio));
        // vision =
        // new Vision(
        // demoDrive::addVisionMeasurement,
        // new VisionIOPhotonVision(camera0Name, robotToCamera0),
        // new VisionIOPhotonVision(camera1Name, robotToCamera1));
        break;

      case SIM:
        // Sim robot, instantiate physics sim IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIOSim(TunerConstants.FrontLeft),
                new ModuleIOSim(TunerConstants.FrontRight),
                new ModuleIOSim(TunerConstants.BackLeft),
                new ModuleIOSim(TunerConstants.BackRight));
        vision =
            new Vision(
                drive::addVisionMeasurement,
                new VisionIOPhotonVisionSim(camera0Name, robotToCamera0, drive::getPose),
                new VisionIOPhotonVisionSim(camera1Name, robotToCamera1, drive::getPose));
        intake = new Intake(new SpoolIOSim(), new BeltsIOSim());
        hopper = new Hopper(new DrumIOSim(), new FeederIOSim());
        shooter = new Shooter(new TiltIOSim(), new FlywheelIOSim(), new TurretIOSim());
        break;

      default:
        // Replayed robot, disable IO implementations
        drive =
            new Drive(
                new GyroIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {},
                new ModuleIO() {});
        vision = new Vision(drive::addVisionMeasurement, new VisionIO() {}, new VisionIO() {});
        intake = new Intake(new SpoolIO() {}, new BeltsIO() {});
        hopper = new Hopper(new DrumIO() {}, new FeederIO() {});
        shooter = new Shooter(new TiltIO() {}, new FlywheelIO() {}, new TurretIO() {});
        break;
    }

    // Set up auto routines
    autoChooser = new LoggedDashboardChooser<>("Auto Choices", AutoBuilder.buildAutoChooser());

    // Set up SysId routines
    autoChooser.addOption(
        "Drive Wheel Radius Characterization", DriveCommands.wheelRadiusCharacterization(drive));
    autoChooser.addOption(
        "Drive Simple FF Characterization", DriveCommands.feedforwardCharacterization(drive));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Forward)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Quasistatic Reverse)",
        drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    autoChooser.addOption(
        "Drive SysId (Dynamic Forward)", drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    autoChooser.addOption(
        "Drive SysId (Dynamic Reverse)", drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));

    // Configure the button bindings
    configureButtonBindings();
  }

  /**
   * Use this method to define your button->command mappings. Buttons can be created by
   * instantiating a {@link GenericHID} or one of its subclasses ({@link
   * edu.wpi.first.wpilibj.Joystick} or {@link XboxController}), and then passing it to a {@link
   * edu.wpi.first.wpilibj2.command.button.JoystickButton}.
   */
  private void configureButtonBindings() {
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

    // Reset gyro to 0° when B button is pressed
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

    // Operator joystick bindings per your spec:
    // Assumptions (adjust indices/constants below if your device maps axes/buttons differently):
    //  - X axis = axis 0
    //  - Y axis = axis 1
    //  - Slider (controls flywheel speed) = axis 2 (range -1..1 mapped to 0..1)
    //  - Single trigger (shoot) = opRightTrigger (thresholded axis 3)

    // Default shooter command: continuously map slider -> flywheel speed and axes -> turret/tilt
    shooter.setDefaultCommand(
        Commands.run(
            () -> {
              // Read slider which reports [0,1] on this joystick
              double rawSlider = operatorJoystick.getRawAxis(2);
              double flywheelPercent = Math.max(0.0, Math.min(1.0, rawSlider)); // clamp 0..1
              // Cap to a safe maximum (tunable)
              double maxFly = 0.95;
              double flySpeed = flywheelPercent * maxFly;

              shooter.setFlywheelOpenLoop(flySpeed, flySpeed);

              // Turret X axis control (scaled)
              double turretSpeed = operatorJoystick.getRawAxis(0) * 0.6;
              shooter.setTurretOpenLoop(turretSpeed);

              // Y axis controls tilt/rocking (scaled and inverted so positive raises)
              double tiltSpeed = -operatorJoystick.getRawAxis(1) * 0.45;
              shooter.setTiltOpenLoop(tiltSpeed);
            },
            shooter));

    // Shoot trigger: while held run hopper feeders and drum to push balls into flywheels. Stop when
    // released (hopper.stop stops both drum and feeders).
    opRightTrigger.whileTrue(
        Commands.run(
            () -> {
              hopper.drumOn();
              hopper.feederForward();
            },
            hopper));
    opRightTrigger.onFalse(Commands.runOnce(hopper::stop, hopper));

    // Intake mappings for Logitech Extreme3D Pro: button 11 -> ingest forward while held,
    // button 12 -> ingest reverse while held. Stop intake on release.
    opBtn11.whileTrue(Commands.run(() -> intake.ingest(0.8), intake));
    opBtn11.onFalse(Commands.runOnce(intake::stop, intake));
    opBtn12.whileTrue(Commands.run(() -> intake.ingest(-0.6), intake));
    opBtn12.onFalse(Commands.runOnce(intake::stop, intake));
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    return autoChooser.get();
  }
}
