// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.Griffins1884.frc2027;

import static org.Griffins1884.frc2027.Config.Subsystems.AUTONOMOUS_ENABLED;
import static org.Griffins1884.frc2027.GlobalConstants.MODE;

import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.time.LocalDateTime;
import java.time.format.DateTimeFormatter;
import org.Griffins1884.frc2027.simV2.simulation.SimulatedArena;
import org.Griffins1884.frc2027.util.LogRollover;
import org.Griffins1884.frc2027.util.RobotLogging;
import org.Griffins1884.frc2027.util.RollingWPILOGWriter;
import org.littletonrobotics.junction.LogFileUtil;
import org.littletonrobotics.junction.LoggedRobot;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.NT4Publisher;
import org.littletonrobotics.junction.wpilog.WPILOGReader;
import org.littletonrobotics.junction.wpilog.WPILOGWriter;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.driverstation.DriverStation;
import org.wpilib.hardware.hal.ThreadsJNI;
import org.wpilib.system.DataLogManager;
import org.wpilib.system.Filesystem;

/**
 * The methods in this class are called automatically corresponding to each mode, as described in
 * the TimedRobot documentation. If you change the name of this class or the package after creating
 * this project, you must also update the Main.java file in the project.
 */
public class Robot extends LoggedRobot {
  private static final DateTimeFormatter LOG_DIR_FORMAT =
      DateTimeFormatter.ofPattern("'nt_'yyyy-MM-dd_HH-mm-ss");

  private Command autonomousCommand;
  private Command characterizationCommand;
  private RobotContainer robotContainer;

  /**
   * This function is run when the robot is first started up and should be used for any
   * initialization code.
   */
  public Robot() {
    Logger.recordMetadata("ProjectName", BuildConstants.MAVEN_NAME);
    Logger.recordMetadata("BuildDate", BuildConstants.BUILD_DATE);
    Logger.recordMetadata("GitSHA", BuildConstants.GIT_SHA);
    Logger.recordMetadata("GitDate", BuildConstants.GIT_DATE);
    Logger.recordMetadata("GitBranch", BuildConstants.GIT_BRANCH);
    Logger.recordMetadata("LoggingMode", GlobalConstants.LOGGING_MODE.name());
    switch (BuildConstants.DIRTY) {
      case 0:
        Logger.recordMetadata("GitDirty", "All changes committed");
        break;
      case 1:
        Logger.recordMetadata("GitDirty", "Uncomitted changes");
        break;
      default:
        Logger.recordMetadata("GitDirty", "Unknown");
        break;
    }

    // Set up data receivers & replay source
    switch (MODE) {
      case REAL:
        // Running on a real robot, use the rollover-safe writer so missing /U storage
        // doesn't
        // crash logging startup.
        RollingWPILOGWriter realWriter = new RollingWPILOGWriter();
        Logger.addDataReceiver(realWriter);
        Logger.addDataReceiver(new NT4Publisher());
        LogRollover.init(realWriter);
        break;

      case SIM:
        // Running a physics simulator, use the rollover-safe writer with NT4 live
        // telemetry.
        RollingWPILOGWriter simWriter = new RollingWPILOGWriter();
        Logger.addDataReceiver(simWriter);
        Logger.addDataReceiver(new NT4Publisher());
        LogRollover.init(simWriter);
        break;

      case REPLAY:
        // Replaying a log, set up replay source
        setUseTiming(false); // Run as fast as possible
        String logPath = LogFileUtil.findReplayLog();
        Logger.setReplaySource(new WPILOGReader(logPath));
        Logger.addDataReceiver(new WPILOGWriter(LogFileUtil.addPathSuffix(logPath, "_sim")));
        LogRollover.init(null);
        break;
    }

    Logger.start();

    initNetworkTablesLogging();

    robotContainer = new RobotContainer();
    robotContainer.tryAutoZeroOdometryToAllianceWall();
  }

  /**
   * This function is called every 20 ms, no matter the mode. Use this for items like diagnostics
   * that you want ran during disabled, autonomous, teleoperated and utility.
   *
   * <p>This runs after the mode specific periodic functions, but before LiveWindow and
   * SmartDashboard integrated updating.
   */
  @Override
  public void robotPeriodic() {
    // Runs the Scheduler.  This is responsible for polling buttons, adding newly-scheduled
    // commands, running already-scheduled commands, removing finished or interrupted commands,
    // and running subsystem periodic() methods.  This must be called from the robot's periodic
    // block in order for anything in the Command-based framework to work.
    ThreadsJNI.setCurrentThreadPriority(99);

    CommandScheduler.getInstance().run();

    robotContainer.periodic();

    ThreadsJNI.setCurrentThreadPriority(10);
  }

  /** This function is called once each time the robot enters Disabled mode. */
  @Override
  public void disabledInit() {
    robotContainer.resetSimulationField();
  }

  @Override
  public void disabledPeriodic() {}

  @Override
  public void autonomousInit() {
    if (characterizationCommand != null) {
      characterizationCommand.cancel();
      characterizationCommand = null;
    }
    if (AUTONOMOUS_ENABLED) {
      autonomousCommand = robotContainer.getAutonomousCommand();
      robotContainer.applyQueuedAutonomousStartPose();

      // schedule the autonomous command (example)
      if (autonomousCommand != null) {
        CommandScheduler.getInstance().schedule(autonomousCommand);
      }
    }
  }

  /** This function is called periodically during autonomous. */
  @Override
  public void autonomousPeriodic() {}

  @Override
  public void autonomousExit() {
    // This makes sure that the autonomous stops running when autonomous mode ends.
  }

  /** This function is called once each time the robot enters operator control. */
  @Override
  public void teleopInit() {
    if (autonomousCommand != null) {
      autonomousCommand.cancel();
    }
    if (characterizationCommand != null) {
      characterizationCommand.cancel();
      characterizationCommand = null;
    }
    robotContainer.setTeleopState();
  }

  /** This function is called periodically during operator control. */
  @Override
  public void teleopPeriodic() {}

  @Override
  public void utilityInit() {
    // Cancels all running commands at the start of utility mode.
    CommandScheduler.getInstance().cancelAll();

    characterizationCommand = robotContainer.getCharacterizationCommand();
    if (characterizationCommand != null) {
      CommandScheduler.getInstance().schedule(characterizationCommand);
      RobotLogging.info("Characterization command scheduled: " + characterizationCommand.getName());
    } else {
      RobotLogging.info("Characterization chooser set to None; nothing scheduled.");
    }
  }

  /** This function is called periodically during utility mode. */
  @Override
  public void utilityPeriodic() {}

  /** This function is called once when the robot is first started up. */
  @Override
  public void simulationInit() {}

  /** This function is called periodically whilst in simulation. */
  @Override
  public void simulationPeriodic() {
    if (MODE == GlobalConstants.RobotMode.SIM) {
      SimulatedArena.getInstance().simulationPeriodic();
    }
  }

  private void initNetworkTablesLogging() {
    if (MODE == GlobalConstants.RobotMode.REPLAY) {
      return;
    }

    Path baseDir =
        Filesystem.getOperatingDirectory().toPath().resolve("logs").resolve("networktables");
    Path sessionDir = baseDir.resolve(LOG_DIR_FORMAT.format(LocalDateTime.now()));
    LogRollover.setActiveNetworkTablesSessionDir(sessionDir);

    boolean dataLogStarted = false;
    boolean sessionDirCreated = false;
    int createAttempts = 0;
    while (!sessionDirCreated) {
      try {
        Files.createDirectories(sessionDir);
        sessionDirCreated = true;
      } catch (IOException e) {
        createAttempts++;
        if (RobotLogging.isDebugMode()) {
          Logger.recordOutput("NTLog/DirCreateAttempts", createAttempts);
        }
        Logger.recordOutput("NTLog/SessionDirCreated", false);
        RobotLogging.warn(
            "[NT Log] Failed to create log directory "
                + sessionDir
                + ": "
                + e.getMessage()
                + " - retrying.");
        try {
          Thread.sleep(100);
        } catch (InterruptedException interrupted) {
          Thread.currentThread().interrupt();
          break;
        }
      }
    }

    try {
      if (sessionDirCreated) {
        DataLogManager.start(sessionDir.toString());
        dataLogStarted = true;
        RobotLogging.debug("[NT Log] Writing to " + sessionDir);
      }
    } catch (IllegalStateException alreadyStarted) {
      dataLogStarted = true;
    }

    if (!dataLogStarted) {
      try {
        DataLogManager.start();
      } catch (IllegalStateException alreadyStarted) {
        // Already started elsewhere, that's fine.
      }
    }

    DataLogManager.logNetworkTables(true);
    DriverStation.startDataLog(DataLogManager.getLog(), true);

    Logger.recordOutput("NTLog/SessionDirCreated", sessionDirCreated);
    Logger.recordOutput("NTLog/Started", dataLogStarted);
  }
}
