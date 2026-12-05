package org.Griffins1884.frc2027.OI;

import org.wpilib.command2.button.Trigger;

import java.util.function.DoubleSupplier;

//Add Buttons to this interface
public interface DriverMap {
  DoubleSupplier getXAxis();

  DoubleSupplier getYAxis();

  DoubleSupplier getRotAxis();

  Trigger resetOdometry();
}
