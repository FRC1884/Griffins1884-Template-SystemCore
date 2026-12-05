// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.Griffins1884.frc2027;

import java.nio.file.Path;
import lombok.Getter;
import org.Griffins1884.frc2027.util.LoggedTunableNumber;
import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.util.Units;
import org.wpilib.system.Filesystem;
import org.wpilib.util.Alert;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 */
public final class GlobalConstants {
  public static final RobotMode MODE = RobotMode.SIM;
  public static final RobotType ROBOT = RobotType.SIMBOT;
  public static final LoggingMode LOGGING_MODE = LoggingMode.COMP;
  public static final double ODOMETRY_FREQUENCY = 250.0;

  public static boolean TUNING_MODE = true;

  public static enum RobotMode {
    /** Running on a real robot. */
    REAL,
    /** Running a physics simulator. */
    SIM,
    /** Replaying from a log file. */
    REPLAY,
  }

  public static enum RobotType {
    COMPBOT,
    SIMBOT
  }

  public static enum LoggingMode {
    DEBUG,
    COMP
  }

  public static boolean isDebugMode() {
    return LOGGING_MODE == LoggingMode.DEBUG;
  }

  public static boolean isCompMode() {
    return LOGGING_MODE == LoggingMode.COMP;
  }

  public static void main(String... args) {
    if (ROBOT == RobotType.SIMBOT) {
      Alert realModeAlert =
          new Alert(
              "Mode Check",
              "SIM robot loaded in REAL mode, gains likely breaking!",
              Alert.Level.MEDIUM);
      realModeAlert.set(true);
      realModeAlert.close();
    }
  }

  public static class FieldConstants {
    public static final FieldType fieldType = FieldType.ANDYMARK;

    // AprilTag related constants
    public static final int aprilTagCount =
        AprilTagLayoutType.OFFICIAL.getLayout().getTags().size();
    public static final double aprilTagWidth = Units.inchesToMeters(6.5);
    public static final AprilTagLayoutType defaultAprilTagType = AprilTagLayoutType.OFFICIAL;

    // Field dimensions
    public static final double fieldLength =
        AprilTagLayoutType.OFFICIAL.getLayout().getFieldLength();
    public static final double fieldWidth = AprilTagLayoutType.OFFICIAL.getLayout().getFieldWidth();

    enum FieldType {
      ANDYMARK("andymark"),
      WELDED("welded");

      FieldType(String jsonFolder) {
        this.jsonFolder = jsonFolder;
        fieldType =
            jsonFolder.equals("andymark")
                ? Fields.FRC_2026_REBUILT_ANDY_MARK
                : Fields.FRC_2026_REBUILT_WELDED;
      }

      @Getter private final String jsonFolder;

      @Getter private final Fields fieldType;
    }

    public enum AprilTagLayoutType {
      OFFICIAL("2026-official"),
      NONE("2026-none");

      private final String name;
      private volatile Field layout;
      private volatile String layoutString;

      AprilTagLayoutType(String name) {
        this.name = name;
      }

      public Field getLayout() {
        if (layout == null) {
          synchronized (this) {
            if (layout == null) {
              @SuppressWarnings("unused")
              Path p =
                  Path.of(
                      Filesystem.getDeployDirectory().getPath(),
                      "apriltags",
                      fieldType.getJsonFolder(),
                      name + ".json");
              layout = fieldType.getFieldType().loadField();
              layoutString = layout.getJson();
            }
          }
        }
        return layout;
      }

      public String getLayoutString() {
        if (layoutString == null) {
          getLayout();
        }
        return layoutString;
      }
    }
  }

  /** PID + FF gains, using LoggedTunableNumber for live tuning. */
  public record Gains(
      LoggedTunableNumber kP,
      LoggedTunableNumber kI,
      LoggedTunableNumber kD,
      LoggedTunableNumber kS,
      LoggedTunableNumber kV,
      LoggedTunableNumber kA,
      LoggedTunableNumber kG) {
    public Gains(String prefix, double kP, double kI, double kD) {
      this(prefix, kP, kI, kD, 0, 0, 0, 0);
    }

    public Gains(String prefix, double kP, double kI, double kD, double kS, double kV, double kA) {
      this(prefix, kP, kI, kD, kS, kV, kA, 0);
    }

    public Gains(
        String prefix,
        double kP,
        double kI,
        double kD,
        double kS,
        double kV,
        double kA,
        double kG) {
      this(
          new LoggedTunableNumber(prefix + "/kP", kP),
          new LoggedTunableNumber(prefix + "/kI", kI),
          new LoggedTunableNumber(prefix + "/kD", kD),
          new LoggedTunableNumber(prefix + "/kS", kS),
          new LoggedTunableNumber(prefix + "/kV", kV),
          new LoggedTunableNumber(prefix + "/kA", kA),
          new LoggedTunableNumber(prefix + "/kG", kG));
    }
  }
}
