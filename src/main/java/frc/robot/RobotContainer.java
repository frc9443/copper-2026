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
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc.robot.commands.DriveCommands;
import frc.robot.controls.DriverControls;
import frc.robot.controls.OperatorControls;
import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.drive.Drive;
import frc.robot.subsystems.drive.GyroIO;
import frc.robot.subsystems.drive.GyroIOPigeon2;
import frc.robot.subsystems.drive.ModuleIO;
import frc.robot.subsystems.drive.ModuleIOSim;
import frc.robot.subsystems.drive.ModuleIOTalonFX;
import frc.robot.subsystems.hopper.DrumIO;
import frc.robot.subsystems.hopper.DrumIOSim;
import frc.robot.subsystems.hopper.DrumIOSparkMax;
import frc.robot.subsystems.hopper.FeederIO;
import frc.robot.subsystems.hopper.FeederIOReal;
import frc.robot.subsystems.hopper.FeederIOSim;
import frc.robot.subsystems.hopper.Hopper;
import frc.robot.subsystems.intake.ArmIO;
import frc.robot.subsystems.intake.ArmIOReal;
import frc.robot.subsystems.intake.ArmIOSim;
import frc.robot.subsystems.intake.BeltsIO;
import frc.robot.subsystems.intake.BeltsIOReal;
import frc.robot.subsystems.intake.BeltsIOSim;
import frc.robot.subsystems.intake.Intake;
import frc.robot.subsystems.shooter.FlywheelIO;
import frc.robot.subsystems.shooter.FlywheelIOReal;
import frc.robot.subsystems.shooter.FlywheelIOSim;
import frc.robot.subsystems.shooter.OldTiltIOReal;
import frc.robot.subsystems.shooter.Shooter;
import frc.robot.subsystems.shooter.TiltIO;
import frc.robot.subsystems.shooter.TiltIOAlt;
import frc.robot.subsystems.shooter.TiltIOAlt2;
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
  //   private final frc.robot.subsystems.old_shooter.Shooter shooter;

  // Controls
  private final DriverControls driverControls = new DriverControls();
  private final OperatorControls operatorControls = new OperatorControls();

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
                new ArmIOReal(kSpoolCanId, kSpoolArmCoderCanId),
                new BeltsIOReal(kOuterBeltCanId, kInnerBeltCanId, kIntakeCanbus));

        hopper =
            new Hopper(
                // new DrumIOReal(kDrumCanId, kHopperCanbus),
                new DrumIOSparkMax(), new FeederIOReal(kFeedFrontCanId, kFeedBackCanId));

        // Shooter: tilt (TalonFXS x2), flywheels (TalonFX x2), turret (Kraken X44 TalonFX)

        //////////// NEW SHOOTER //////////////////

        var tiltImpl =
            switch (1) {
              case 1 -> new OldTiltIOReal(
                  kTiltLeftCanId, kTiltRightCanId, kTurretCWLimitDio, kTurretCCWLimitDio);
              case 2 -> new TiltIOAlt(kTiltLeftCanId, kTiltRightCanId);
              case 3 -> new TiltIOAlt2(kTiltLeftCanId, kTiltRightCanId);
              default -> new TiltIOReal(kTiltLeftCanId, kTiltRightCanId);
            };

        shooter =
            new Shooter(
                tiltImpl,
                new FlywheelIOReal(kFlyOuterCanId, kFlyInnerCanId),
                new TurretIOReal(kTurretCanId, kTurretCWLimitDio, kTurretCCWLimitDio));

        //////////// OLD SHOOTER ////////////////// (from last event)

        // shooter = new frc.robot.subsystems.old_shooter.Shooter(
        //     new frc.robot.subsystems.old_shooter.TiltIOReal(kTiltLeftCanId, kTiltRightCanId, 4,
        // 5),
        //     new frc.robot.subsystems.old_shooter.FlywheelIOReal(kFlyOuterCanId, kFlyInnerCanId),
        //     new frc.robot.subsystems.old_shooter.TurretIOReal(kTurretCanId, kTurretCWLimitDio,
        // kTurretCCWLimitDio));

        ////////////////////////////////////////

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
        intake = new Intake(new ArmIOSim(), new BeltsIOSim());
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
        intake = new Intake(new ArmIO() {}, new BeltsIO() {});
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

    // Configure the button bindings (moved into controls package)
    driverControls.configureBindings(drive, vision, intake);
    operatorControls.configureBindings(shooter, hopper);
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
