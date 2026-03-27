package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.*;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.system.plant.LinearSystemId;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.wpilibj.simulation.DCMotorSim;

/** Simulated implementation of {@link FlywheelIO} using two DCMotorSim instances. */
public class FlywheelIOSim implements FlywheelIO {
  private static final DCMotor FLY_MOTOR = DCMotor.getKrakenX60Foc(1);

  // PID controllers for each flywheel
  private final edu.wpi.first.math.controller.PIDController outerPID =
      new edu.wpi.first.math.controller.PIDController(0.2, 0.0, 0.0);
  private final edu.wpi.first.math.controller.PIDController innerPID =
      new edu.wpi.first.math.controller.PIDController(0.2, 0.0, 0.0);

  private static final double FLY_MOI = 0.001;
  private static final double FLY_GEAR_RATIO = 1.0;

  private final DCMotorSim outerSim;
  private final DCMotorSim innerSim;

  private AngularVelocity outerTarget = null;
  private AngularVelocity innerTarget = null;
  private double outerOutput = 0.0;
  private double innerOutput = 0.0;

  public FlywheelIOSim() {
    outerSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(FLY_MOTOR, FLY_MOI, FLY_GEAR_RATIO), FLY_MOTOR);
    innerSim =
        new DCMotorSim(
            LinearSystemId.createDCMotorSystem(FLY_MOTOR, FLY_MOI, FLY_GEAR_RATIO), FLY_MOTOR);
  }

  @Override
  public void updateInputs(FlywheelIOInputs inputs) {
    if (outerTarget != null) {
      outerPID.setSetpoint(outerTarget.in(RotationsPerSecond));
      double outerVelRPS = outerSim.getAngularVelocityRPM() / 60.0;
      outerOutput = Math.max(-1.0, Math.min(1.0, outerPID.calculate(outerVelRPS)));
    }

    if (innerTarget != null) {
      innerPID.setSetpoint(innerTarget.in(RotationsPerSecond));
      double innerVelRPS = innerSim.getAngularVelocityRPM() / 60.0;
      innerOutput = Math.max(-1.0, Math.min(1.0, innerPID.calculate(innerVelRPS)));
    }

    outerSim.setInputVoltage(outerOutput * 12.0);
    innerSim.setInputVoltage(innerOutput * 12.0);
    outerSim.update(0.02);
    innerSim.update(0.02);

    inputs.connected = true;
    inputs.outerAppliedVolts = Volts.of(outerSim.getInputVoltage());
    inputs.outerVelocity = RotationsPerSecond.of(outerSim.getAngularVelocityRPM() / 60.0);
    inputs.outerCurrentAmps = Amps.of(Math.abs(outerSim.getCurrentDrawAmps()));
    inputs.innerAppliedVolts = Volts.of(innerSim.getInputVoltage());
    inputs.innerVelocity = RotationsPerSecond.of(innerSim.getAngularVelocityRPM() / 60.0);
    inputs.innerCurrentAmps = Amps.of(Math.abs(innerSim.getCurrentDrawAmps()));
  }

  @Override
  public void setOpenLoop(double outerSpeed, double innerSpeed) {
    outerTarget = null;
    innerTarget = null;
    outerOutput = Math.max(-1.0, Math.min(1.0, outerSpeed));
    innerOutput = Math.max(-1.0, Math.min(1.0, innerSpeed));
  }

  @Override
  public void setVelocity(AngularVelocity outerVelocity, AngularVelocity innerVelocity) {
    // Set the setpoints for the PID controllers (in rotations per second)
    outerTarget = outerVelocity;
    innerTarget = innerVelocity;
  }

  @Override
  public void stop() {
    outerOutput = 0.0;
    innerOutput = 0.0;
  }

  // Package-visible helpers for tests
  double getOuterOutput() {
    return outerOutput;
  }

  double getInnerOutput() {
    return innerOutput;
  }
}
