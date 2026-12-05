package org.Griffins1884.frc2027.OI;

import java.util.function.DoubleSupplier;
import org.wpilib.command2.button.Trigger;

// Add Buttons to this interface
public interface DriverMap {
  DoubleSupplier getXAxis();

  DoubleSupplier getYAxis();

  DoubleSupplier getRotAxis();

  Trigger resetOdometry();
}
