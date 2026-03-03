package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

/** Basic tests for the Intake subsystem behavior. */
public class IntakeTest {
  @Test
  public void testIngestPreventedWhenRetracted() {
    SpoolIOSim spoolSim = new SpoolIOSim();
    BeltsIOSim beltsSim = new BeltsIOSim();
    Intake intake = new Intake(spoolSim, beltsSim);

    // Ensure spool is retracted initially
    intake.periodic();
    assertFalse(intake.isExtended(), "Intake should start retracted in sim");

    // Try to ingest while retracted
    intake.ingest(1.0);
    // Belts sim should not run
    assertEquals(0.0, beltsSim.getMotorOutput(), 1e-6, "Belts should not spin while retracted");
  }

  @Test
  public void testIngestAllowedWhenExtended() {
    SpoolIOSim spoolSim = new SpoolIOSim();
    BeltsIOSim beltsSim = new BeltsIOSim();
    Intake intake = new Intake(spoolSim, beltsSim);

    // Extend the spool in sim
    spoolSim.setOpenLoop(1.0);
    intake.periodic(); // update inputs so intake sees extended
    assertTrue(intake.isExtended(), "Intake should report extended after spool sim extension");

    // Ingest should run now
    intake.ingest(0.8);
    assertEquals(0.8, beltsSim.getMotorOutput(), 1e-6, "Belts should spin when extended");
  }
}
