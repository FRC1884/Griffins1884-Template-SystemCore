package org.Griffins1884.frc2027;

import static org.Griffins1884.frc2027.GlobalConstants.ROBOT;

import com.ctre.phoenix6.CANBus;
import org.wpilib.hardware.bus.CANPort;

public class CanIDConstants {
  public static class CanBuses {
    public static final CANBus MODULE_IO_FULL_KRAKEN_BUS = new CANBus(CanPorts.SWERVE);
  }

  public static class CanPorts {
    public static final CANPort SWERVE = CANPort.CAN_S0;
  }

  public static class SwerveCan {
    public static final int PIGEON_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 60;
        };

    // Front Right
    public static final int FRD_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 1;
        };
    public static final int FRR_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 2;
        };
    public static final int FRR_CANCODER_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 3;
        };

    // Front Left
    public static final int FLD_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 4;
        };
    public static final int FLR_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 5;
        };
    public static final int FLR_CANCODER_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 6;
        };

    // Back Right
    public static final int BRD_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 7;
        };
    public static final int BRR_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 8;
        };
    public static final int BRR_CANCODER_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 9;
        };

    // Back Left
    public static final int BLD_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 10;
        };
    public static final int BLR_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 11;
        };
    public static final int BLR_CANCODER_ID =
        switch (ROBOT) {
          case COMPBOT, SIMBOT -> 12;
        };
  }

  public static class SubsystemCan {}
}
