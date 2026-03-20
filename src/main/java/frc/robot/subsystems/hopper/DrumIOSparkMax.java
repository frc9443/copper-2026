package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;

import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.filter.Debouncer;
import frc.robot.util.LoggedTunableNumber;

/** Real hardware implementation of {@link DrumIO} using a REV SparkFlex (NEO Vortex) device. */
public class DrumIOSparkMax implements DrumIO {
  private final SparkMax drumMotor;
  private final RelativeEncoder encoder;

  // Default CAN ID for the drum SparkMax (NEO Vortex)
  private static final int kDefaultCanId = 22;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  // Closed-loop velocity tuning
  private static final LoggedTunableNumber kDrumMaxRps =
      new LoggedTunableNumber("Hopper/DrumMaxRps", 6.0);
  private static final LoggedTunableNumber kDrumP = new LoggedTunableNumber("Hopper/DrumVelP", 1.0);
  private static final LoggedTunableNumber kDrumI = new LoggedTunableNumber("Hopper/DrumVelI", 0.0);
  private static final LoggedTunableNumber kDrumD = new LoggedTunableNumber("Hopper/DrumVelD", 0.0);

  private final PIDController velController =
      new PIDController(kDrumP.get(), kDrumI.get(), kDrumD.get());
  // Target velocity in rotations per second
  private volatile double targetRps = 0.0;

  /**
   * Create a DrumIOReal.
   *
   * @param canId CAN ID for the SparkFlex controlling the drum (NEO Vortex)
   */
  public DrumIOSparkMax(int canId) {
    drumMotor = new SparkMax(canId, MotorType.kBrushless);
    encoder = drumMotor.getEncoder();

    var config = new SparkFlexConfig();
    config.idleMode(IdleMode.kCoast);
    config.inverted(false);
    drumMotor.configure(
        config, com.revrobotics.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  /** Convenience constructor that uses the default CAN ID (22). */
  public DrumIOSparkMax() {
    this(kDefaultCanId);
  }

  @Override
  public void updateInputs(DrumIOInputs inputs) {
    inputs.connected = connectedDebounce.calculate(drumMotor.getLastError() == REVLibError.kOk);
    inputs.drumAppliedVolts = Volts.of(drumMotor.getAppliedOutput() * drumMotor.getBusVoltage());
    // encoder.getVelocity() returns RPM
    inputs.drumVelocity = RotationsPerSecond.of(encoder.getVelocity() / 60.0);
    inputs.drumCurrentAmps = Amps.of(drumMotor.getOutputCurrent());

    // Update PID gains from tunables
    velController.setP(kDrumP.get());
    velController.setI(kDrumI.get());
    velController.setD(kDrumD.get());

    // Compute closed-loop control to reach targetRps
    double currentRps = encoder.getVelocity() / 60.0;
    if (Math.abs(targetRps) < 1e-6) {
      // target zero -> stop motor
      drumMotor.stopMotor();
    } else {
      double volts = velController.calculate(currentRps, targetRps);
      // Clamp to bus voltage
      double maxVolts = drumMotor.getBusVoltage();
      if (volts > maxVolts) volts = maxVolts;
      if (volts < -maxVolts) volts = -maxVolts;
      drumMotor.setVoltage(volts);
    }
  }

  @Override
  public void setDrumOpenLoop(double output) {
    // Interpret output as a normalized fraction (-1..1) of the max RPS and run closed-loop
    if (Math.abs(output) > 0.001) {
      double maxRps = kDrumMaxRps.get();
      // Invert sign so positive input spins the Vortex in the opposite direction
      targetRps = -output * maxRps;
    } else {
      targetRps = 0.0;
    }
  }

  @Override
  public void stop() {
    drumMotor.stopMotor();
  }
}
