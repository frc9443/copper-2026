package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;
import frc.robot.util.LoggedTunableNumber;

/** Simulated implementation of {@link TiltIO} using two DCMotorSim instances. */
public class TiltIOSim implements TiltIO {
  private static final DCMotor TILT_MOTOR = DCMotor.getKrakenX60Foc(1);
  private static final LoggedTunableNumber kTiltMOI =
      new LoggedTunableNumber("Shooter/TiltMOI", 0.001);
  private static final LoggedTunableNumber kTiltGearRatio =
      new LoggedTunableNumber("Shooter/TiltGearRatio", 1.0);

  private final DCMotorSim leftSim;
  private final DCMotorSim rightSim;

  private double leftOutput = 0.0;
  private double rightOutput = 0.0;

  public TiltIOSim() {
    leftSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(TILT_MOTOR, kTiltMOI.get(), kTiltGearRatio.get()),
            TILT_MOTOR);
    rightSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(TILT_MOTOR, kTiltMOI.get(), kTiltGearRatio.get()),
            TILT_MOTOR);
  }

  @Override
  public void updateInputs(TiltIOInputs inputs) {
    leftSim.setInputVoltage(leftOutput * 12.0);
    rightSim.setInputVoltage(rightOutput * 12.0);
    leftSim.update(0.02);
    rightSim.update(0.02);

    // PID position control (simulate both sides tracking together)
    double currentRot = leftSim.getAngularPositionRad() / (2.0 * Math.PI);
    double pidOutput = positionPID.calculate(currentRot, targetPositionRotations);
    leftOutput = Math.max(-1.0, Math.min(1.0, pidOutput));
    rightOutput = leftOutput;

    inputs.connected = true;
    inputs.leftPosition = Rotations.of(leftSim.getAngularPositionRad() / (2.0 * Math.PI));
    inputs.leftAppliedVolts = Volts.of(leftSim.getInputVoltage());
    inputs.leftCurrentAmps = Amps.of(Math.abs(leftSim.getCurrentDrawAmps()));
    inputs.rightPosition = Rotations.of(rightSim.getAngularPositionRad() / (2.0 * Math.PI));
    inputs.rightAppliedVolts = Volts.of(rightSim.getInputVoltage());
    inputs.rightCurrentAmps = Amps.of(Math.abs(rightSim.getCurrentDrawAmps()));

    // No physical limit switches in this simple sim; leave false. Tests may set these if needed.
    inputs.upperLimit = false;
    inputs.lowerLimit = false;
  }

  @Override
  public void setOpenLoop(double speed) {
    leftOutput = Math.max(-1.0, Math.min(1.0, speed));
    rightOutput = Math.max(-1.0, Math.min(1.0, speed));
  }

  // PID controller for position control
  private final PIDController positionPID = new PIDController(8.0, 0.0, 0.2); // Tune as needed
  private double targetPositionRotations = 0.0;

  @Override
  public void setPosition(edu.wpi.first.units.measure.Angle position) {
    // Set target position in rotations
    targetPositionRotations = position.in(Rotations);
  }

  @Override
  public void stop() {
    leftOutput = 0.0;
    rightOutput = 0.0;
  }

  // Package-visible helpers for tests
  double getLeftOutput() {
    return leftOutput;
  }

  double getRightOutput() {
    return rightOutput;
  }
}
