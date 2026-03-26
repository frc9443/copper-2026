package frc.robot.subsystems.shooter;

import static edu.wpi.first.units.Units.Degrees;
import static org.junit.jupiter.api.Assertions.*;

import org.junit.jupiter.api.Test;

class VirtualContinuousTurretTest {

  static class MockTurretIO implements TurretIO {
    public double lastSetPosition = Double.NaN;
    public boolean positionCalled = false;

    @Override
    public void setPosition(edu.wpi.first.units.measure.Angle position) {
      lastSetPosition = position.in(Degrees);
      positionCalled = true;
    }
  }

  static class MockTiltIO implements TiltIO {
    public double lastSetPosition = Double.NaN;
    public boolean positionCalled = false;

    @Override
    public void setPosition(edu.wpi.first.units.measure.Angle position) {
      lastSetPosition = position.in(Degrees);
      positionCalled = true;
    }
  }

  @Test
  void testInitialNotInverted() {
    var turret = new VirtualContinuousTurret(new MockTurretIO(), new MockTiltIO());
    assertFalse(turret.isInverted());
  }

  @Test
  void testAngleBelow180NotInverted() {
    var mockTurret = new MockTurretIO();
    var turret = new VirtualContinuousTurret(mockTurret, new MockTiltIO());
    turret.setAngle(Degrees.of(90));
    assertFalse(turret.isInverted());
    assertEquals(90, turret.getLastVirtualAngle(), 1e-6);
    assertTrue(mockTurret.positionCalled, "Turret setPosition should be called");
    assertEquals(90, mockTurret.lastSetPosition, 1e-6, "Turret setPosition should be set to 90");
  }

  @Test
  void testAngleAbove180Inverted() {
    var mockTurret = new MockTurretIO();
    var turret = new VirtualContinuousTurret(mockTurret, new MockTiltIO());
    turret.setAngle(Degrees.of(200));
    assertTrue(turret.isInverted());
    assertEquals(200, turret.getLastVirtualAngle(), 1e-6);
    assertTrue(mockTurret.positionCalled, "Turret setPosition should be called");
    // When inverted, turret angle is mapped to [0,180] (200-180=20)
    assertEquals(
        20, mockTurret.lastSetPosition, 1e-6, "Turret setPosition should be set to 20 (200-180)");
  }

  @Test
  void testWrapAround360() {
    var mockTurret = new MockTurretIO();
    var turret = new VirtualContinuousTurret(mockTurret, new MockTiltIO());
    turret.setAngle(Degrees.of(370));
    assertFalse(turret.isInverted());
    assertEquals(370, turret.getLastVirtualAngle(), 1e-6);
    assertTrue(mockTurret.positionCalled, "Turret setPosition should be called");
    assertEquals(
        10, mockTurret.lastSetPosition, 1e-6, "Turret setPosition should be set to 10 (370-360)");
    mockTurret.positionCalled = false;
    turret.setAngle(Degrees.of(540)); // 540 = 180
    assertFalse(turret.isInverted());
    assertTrue(mockTurret.positionCalled, "Turret setPosition should be called");
    assertEquals(
        180, mockTurret.lastSetPosition, 1e-6, "Turret setPosition should be set to 180 (540-360)");
    mockTurret.positionCalled = false;
    turret.setAngle(Degrees.of(181));
    assertTrue(turret.isInverted());
    assertTrue(mockTurret.positionCalled, "Turret setPosition should be called");
    assertEquals(
        1, mockTurret.lastSetPosition, 1e-6, "Turret setPosition should be set to 1 (181-180)");
  }

  @Test
  void testTiltClampingAndInversion() {
    var mockTilt = new MockTiltIO();
    var turret = new VirtualContinuousTurret(new MockTurretIO(), mockTilt);
    turret.setTilt(Degrees.of(-10)); // Clamp to 0
    assertTrue(mockTilt.positionCalled, "Tilt setPosition should be called");
    assertEquals(0, mockTilt.lastSetPosition, 1e-6, "Tilt setPosition should be clamped to 0");
    mockTilt.positionCalled = false;
    turret.setTilt(Degrees.of(10)); // Normal
    assertTrue(mockTilt.positionCalled, "Tilt setPosition should be called");
    assertEquals(10, mockTilt.lastSetPosition, 1e-6, "Tilt setPosition should be set to 10");
    turret.setAngle(Degrees.of(200)); // Invert
    assertTrue(turret.isInverted());
    mockTilt.positionCalled = false;
    turret.setTilt(Degrees.of(22)); // Max
    assertTrue(mockTilt.positionCalled, "Tilt setPosition should be called");
    assertEquals(
        -22, mockTilt.lastSetPosition, 1e-6, "Tilt setPosition should be -22 when inverted");
    mockTilt.positionCalled = false;
    turret.setTilt(Degrees.of(30)); // Clamp to 22
    assertTrue(mockTilt.positionCalled, "Tilt setPosition should be called");
    // When inverted, tilt is negated
    assertEquals(
        -22, mockTilt.lastSetPosition, 1e-6, "Tilt setPosition should be -22 when inverted");
  }
}
