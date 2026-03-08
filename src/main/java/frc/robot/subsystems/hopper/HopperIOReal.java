package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;
import static frc.robot.Constants.HopperConstants.kLaserCanId;
import static frc.robot.util.PhoenixUtil.*;

import au.grapplerobotics.LaserCan;
import com.ctre.phoenix6.BaseStatusSignal;
import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.ParentDevice;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkFlex;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.Constants.HopperConstants;

/** Real hardware implementation of {@link HopperIO}. */
public class HopperIOReal implements HopperIO {
  private final TalonFX drumMotor;
  private final VoltageOut drumVoltageRequest = new VoltageOut(0.0);
  private final StatusSignal<AngularVelocity> drumVelocity;
  private final StatusSignal<Voltage> drumAppliedVolts;
  private final StatusSignal<Current> drumCurrent;

  private final SparkFlex feederFront;
  private final SparkFlex feederBack;

  // LaserCAN sensor (direct binding to vendor class)
  private final LaserCan laser;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a HopperIOReal.
   *
   * @param drumCanId CAN ID for the drum (Kraken X44/TalonFX)
   * @param feedFrontCanId CAN ID for front feeder (NEO)
   * @param feedBackCanId CAN ID for back feeder (NEO)
   * @param canbus CAN bus for the devices
   */
  public HopperIOReal(int drumCanId, int feedFrontCanId, int feedBackCanId, CANBus canbus) {
    // Drum -> TalonFX
    drumMotor = new TalonFX(drumCanId, canbus);

    var talonCfg = new TalonFXConfiguration();
    talonCfg.MotorOutput.NeutralMode = NeutralModeValue.Coast;
    talonCfg.MotorOutput.Inverted = InvertedValue.CounterClockwise_Positive;
    tryUntilOk(5, () -> drumMotor.getConfigurator().apply(talonCfg, 0.25));

    drumVelocity = drumMotor.getVelocity();
    drumAppliedVolts = drumMotor.getMotorVoltage();
    drumCurrent = drumMotor.getStatorCurrent();

    BaseStatusSignal.setUpdateFrequencyForAll(50.0, drumVelocity, drumAppliedVolts, drumCurrent);
    ParentDevice.optimizeBusUtilizationForAll(drumMotor);

    // Feeders -> REV NEO (SparkFlex)
    feederFront = new SparkFlex(feedFrontCanId, MotorType.kBrushless);
    feederBack = new SparkFlex(feedBackCanId, MotorType.kBrushless);

    var config = new SparkFlexConfig();
    config.idleMode(IdleMode.kCoast);
    config.inverted(false);

    feederFront.configure(
        config, com.revrobotics.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    feederBack.configure(
        config, com.revrobotics.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Instantiate LaserCAN sensor using the vendor class. We expect a simple constructor
    // taking the device ID; if it throws, we set laser to null and continue.
    LaserCan l = null;
    try {
      l = new LaserCan(kLaserCanId);
    } catch (Throwable t) {
      l = null;
    }
    laser = l;
  }

  @Override
  public void updateInputs(HopperIOInputs inputs) {
    var drumStatus = BaseStatusSignal.refreshAll(drumVelocity, drumAppliedVolts, drumCurrent);
    inputs.connected =
        connectedDebounce.calculate(
            drumStatus.isOK()
                && feederFront.getLastError() == REVLibError.kOk
                && feederBack.getLastError() == REVLibError.kOk);

    inputs.drumAppliedVolts = drumAppliedVolts.getValue();
    inputs.drumVelocity = drumVelocity.getValue();
    inputs.drumCurrentAmps = drumCurrent.getValue();

    // Feeders are expected to run at matching speeds; report averaged values
    inputs.feederAppliedVolts =
        Volts.of(
            (feederFront.getAppliedOutput() * feederFront.getBusVoltage()
                    + feederBack.getAppliedOutput() * feederBack.getBusVoltage())
                / 2.0);
    inputs.feederVelocity =
        RotationsPerSecond.of(
            (feederFront.getEncoder().getVelocity() + feederBack.getEncoder().getVelocity())
                / 120.0);
    inputs.feederCurrentAmps =
        Amps.of((feederFront.getOutputCurrent() + feederBack.getOutputCurrent()) / 2.0);

    // If we were able to instantiate a LaserCAN sensor, read it reflectively
    boolean ball = false;
    if (laser != null
        && laser.getMeasurement().distance_mm
            < HopperConstants.kBallPresentThreshold.in(Millimeters)) {
      ball = true;
    }
    inputs.ballPresent = ball;

    // Safety: stop motors if anything indicates an error (basic precaution)
    if (!inputs.connected) {
      drumMotor.stopMotor();
      feederFront.stopMotor();
      feederBack.stopMotor();
    }
  }

  @Override
  public void setDrumOpenLoop(double output) {
    // Use TalonFX voltage control similar to BeltsIOReal
    drumMotor.setControl(drumVoltageRequest.withOutput(output * 12.0));
  }

  @Override
  public void setFeederOpenLoop(double output) {
    feederFront.setVoltage(output * feederFront.getBusVoltage());
    feederBack.setVoltage(output * feederBack.getBusVoltage());
  }

  @Override
  public void stop() {
    drumMotor.stopMotor();
    feederFront.stopMotor();
    feederBack.stopMotor();
  }
}
