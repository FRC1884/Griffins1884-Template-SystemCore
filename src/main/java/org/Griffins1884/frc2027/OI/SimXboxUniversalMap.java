package org.Griffins1884.frc2027.OI;

import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.ParallelCommandGroup;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;

import java.util.function.DoubleSupplier;

import static org.wpilib.command2.Commands.startEnd;
import static org.wpilib.driverstation.GenericHID.RumbleType.*;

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
