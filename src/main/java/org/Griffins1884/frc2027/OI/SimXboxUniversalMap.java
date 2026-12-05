package org.Griffins1884.frc2027.OI;

import static org.wpilib.driverstation.GenericHID.RumbleType.*;

import java.util.function.DoubleSupplier;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;

public class SimXboxUniversalMap extends CommandXboxController implements DriverMap {
  /**
   * Construct an instance of a controller.
   *
   * @param port The port index on the Driver Station that the controller is plugged into.
   */
  public SimXboxUniversalMap(int port) {
    super(port);
  }

  @Override
  public DoubleSupplier getXAxis() {
    return () -> -getLeftX();
  }

  @Override
  public DoubleSupplier getYAxis() {
    return () -> -getLeftY();
  }

  @Override
  public DoubleSupplier getRotAxis() {
    return () -> -getRightX();
  }

  @Override
  public Trigger resetOdometry() {
    return menu();
  }
}
