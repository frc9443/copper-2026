// Copyright (c) 2024 FRC 6328
// http://github.com/Mechanical-Advantage
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file at
// the root directory of this project.

package frc.robot.util;

import java.util.function.DoubleSupplier;
import org.littletonrobotics.junction.networktables.LoggedNetworkNumber;

/**
 * Convenience wrapper for LoggedNetworkNumber that adds the Tuning prefix and acts as a
 * DoubleSupplier
 */
public class LoggedTunableNumber extends LoggedNetworkNumber implements DoubleSupplier {
  public LoggedTunableNumber(String key) {
    super("/Tuning/" + key);
  }

  public LoggedTunableNumber(String key, double defaultValue) {
    super("/Tuning/" + key, defaultValue);
  }

  @Override
  public double getAsDouble() {
    return get();
  }
}
