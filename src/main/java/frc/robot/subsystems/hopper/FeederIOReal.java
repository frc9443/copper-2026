package frc.robot.subsystems.hopper;

import static edu.wpi.first.units.Units.*;
import static frc.robot.Constants.HopperConstants.kLaserCanId;

import au.grapplerobotics.LaserCan;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkFlexConfig;
import edu.wpi.first.math.filter.Debouncer;
import frc.robot.Constants.HopperConstants;

/** Real hardware implementation of {@link FeederIO}. */
public class FeederIOReal implements FeederIO {
  private final SparkMax feederFront;
  private final SparkMax feederBack;

  private final LaserCan laser;

  private final Debouncer connectedDebounce = new Debouncer(0.5, Debouncer.DebounceType.kFalling);

  /**
   * Create a FeederIOReal.
   *
   * @param feedFrontCanId CAN ID for the front feeder (NEO Vortex/SparkFlex)
   * @param feedBackCanId CAN ID for the back feeder (NEO Vortex/SparkFlex)
   */
  public FeederIOReal(int feedFrontCanId, int feedBackCanId) {
    feederFront = new SparkMax(feedFrontCanId, MotorType.kBrushless);
    feederBack = new SparkMax(feedBackCanId, MotorType.kBrushless);

    var config = new SparkFlexConfig();
    config.idleMode(IdleMode.kBrake);
    config.inverted(false);
    config.smartCurrentLimit(50);

    feederFront.configure(
        config, com.revrobotics.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    feederBack.configure(
        config, com.revrobotics.ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    laser = new LaserCan(kLaserCanId);
  }

  @Override
  public void updateInputs(FeederIOInputs inputs) {
    inputs.connected =
        connectedDebounce.calculate(
            feederFront.getLastError() == REVLibError.kOk
                && feederBack.getLastError() == REVLibError.kOk);

    inputs.frontFeederAppliedVolts =
        Volts.of(feederFront.getAppliedOutput() * feederFront.getBusVoltage());
    inputs.frontFeederVelocity =
        RotationsPerSecond.of(feederFront.getEncoder().getVelocity() / 60.0);
    inputs.frontFeederCurrentAmps = Amps.of(feederFront.getOutputCurrent());

    inputs.backFeederAppliedVolts =
        Volts.of(feederBack.getAppliedOutput() * feederBack.getBusVoltage());
    inputs.backFeederVelocity = RotationsPerSecond.of(feederBack.getEncoder().getVelocity() / 60.0);
    inputs.backFeederCurrentAmps = Amps.of(feederBack.getOutputCurrent());

    LaserCan.Measurement measurement = laser.getMeasurement();
    inputs.ballPresent =
        measurement != null
            && measurement.status == LaserCan.LASERCAN_STATUS_VALID_MEASUREMENT
            && measurement.distance_mm < HopperConstants.kBallPresentThreshold.in(Millimeters);
  }

  @Override
  public void setFeederOpenLoop(double output) {
    feederFront.setVoltage(output * feederFront.getBusVoltage() * -1);
    feederBack.setVoltage(output * feederBack.getBusVoltage() * -1);
  }

  @Override
  public void stop() {
    feederFront.stopMotor();
    feederBack.stopMotor();
  }
}
