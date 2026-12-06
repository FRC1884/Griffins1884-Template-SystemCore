// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package org.Griffins1884.frc2027;

import static org.Griffins1884.frc2027.Config.Controllers.getDriverController;
import static org.Griffins1884.frc2027.Config.Subsystems.*;
import static org.Griffins1884.frc2027.GlobalConstants.MODE;
import static org.Griffins1884.frc2027.subsystems.swerve.SwerveConstants.*;
import static org.Griffins1884.frc2027.subsystems.vision.AprilTagVisionConstants.*;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PPLibTelemetry;
import com.pathplanner.lib.util.PathPlannerLogging;
import java.io.IOException;
import java.util.Optional;
import org.Griffins1884.frc2027.OI.DriverMap;
import org.Griffins1884.frc2027.commands.AutoCommands;
import org.Griffins1884.frc2027.commands.DriveCommands;
import org.Griffins1884.frc2027.mechanisms.RobotMechanismDefinitions;
import org.Griffins1884.frc2027.sim3d.CommandableDriveSimulationAdapter;
import org.Griffins1884.frc2027.sim3d.DriveSimulationAdapter;
import org.Griffins1884.frc2027.sim3d.SwerveCorner;
import org.Griffins1884.frc2027.sim3d.TerrainAwareSwerveSimulation;
import org.Griffins1884.frc2027.sim3d.integration.DriveSimulationFactories;
import org.Griffins1884.frc2027.simV2.simulation.SimulatedArena;
import org.Griffins1884.frc2027.simV2.simulation.drivesims.SwerveDriveSimulation;
import org.Griffins1884.frc2027.simulation.maple.MapleArenaSetup;
import org.Griffins1884.frc2027.simulation.maple.Rebuilt2026FieldModel;
import org.Griffins1884.frc2027.simulation.visualization.RobotStateVisualizer;
import org.Griffins1884.frc2027.subsystems.Superstructure;
import org.Griffins1884.frc2027.subsystems.swerve.*;
import org.Griffins1884.frc2027.subsystems.vision.*;
import org.json.simple.parser.ParseException;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.Commands;
import org.wpilib.command2.button.CommandGamepad;
import org.wpilib.command2.button.Trigger;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer implements AutoCloseable {
  private static final double ODOMETRY_RESET_VISION_SUPPRESS_SECONDS = 0.35;

  private final SwerveSubsystem drive;
  private CommandableDriveSimulationAdapter driveSimulation;
  private TerrainAwareSwerveSimulation mapleDriveSimulation;
  private ModuleConfigurationWorker swerveConfigurationWorker;

  private final DriverMap driver = getDriverController();

  private final LoggedNetworkChooser<Command> characterizationChooser;
  private final Command characterizationIdleCommand;

  private final Superstructure superstructure;
  private final Vision vision;
  private final RobotStateVisualizer robotStateVisualizer;
  private boolean autoAllianceZeroed = false;

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    RobotMechanismDefinitions.all();
    characterizationChooser = new LoggedNetworkChooser<>("Characterization/Diagnostics");
    characterizationIdleCommand = Commands.none();
    characterizationChooser.addDefault("None", characterizationIdleCommand);

    if (DRIVETRAIN_ENABLED) {
      drive =
          switch (MODE) {
            case REAL:
              swerveConfigurationWorker = new ModuleConfigurationWorker(RobotState::isDisabled);
              // Real robot, instantiate hardware IO implementations
              yield new SwerveSubsystem(
                  switch (GYRO_TYPE) {
                    case PIGEON -> new GyroIOPigeon2();
                    case ADIS -> new GyroIO() {};
                  },
                  new ModuleIOFullKraken(FRONT_LEFT, swerveConfigurationWorker),
                  new ModuleIOFullKraken(FRONT_RIGHT, swerveConfigurationWorker),
                  new ModuleIOFullKraken(BACK_LEFT, swerveConfigurationWorker),
                  new ModuleIOFullKraken(BACK_RIGHT, swerveConfigurationWorker));
            case SIM:
              MapleArenaSetup.ensure2026RebuiltArena();
              this.driveSimulation =
                  requireCommandableDriveSimulation(
                      DriveSimulationFactories.mapleTerrainAware(
                          new SwerveDriveSimulation(
                              SwerveConstants.MAPLE_SIM_CONFIG, new Pose2d(3, 3, new Rotation2d())),
                          Rebuilt2026FieldModel.contactModel(),
                          Rebuilt2026FieldModel.CHASSIS_FOOTPRINT,
                          Rebuilt2026FieldModel.CHASSIS_MASS_PROPERTIES));
              this.mapleDriveSimulation = requireMapleTerrainAwareSimulation(driveSimulation);
              // Add the simulated drivetrain to the simulation field
              SimulatedArena.getInstance()
                  .addDriveTrainSimulation(mapleDriveSimulation.mapleSimulation());

              // Sim robot, instantiate physics sim IO implementations
              yield new SwerveSubsystem(
                  new GyroIOSim(mapleDriveSimulation),
                  new ModuleIOSim(
                      mapleDriveSimulation,
                      SwerveCorner.FRONT_LEFT,
                      mapleDriveSimulation.getModules()[0]),
                  new ModuleIOSim(
                      mapleDriveSimulation,
                      SwerveCorner.FRONT_RIGHT,
                      mapleDriveSimulation.getModules()[1]),
                  new ModuleIOSim(
                      mapleDriveSimulation,
                      SwerveCorner.REAR_LEFT,
                      mapleDriveSimulation.getModules()[2]),
                  new ModuleIOSim(
                      mapleDriveSimulation,
                      SwerveCorner.REAR_RIGHT,
                      mapleDriveSimulation.getModules()[3]));

            default:
              // Replayed robot, disable IO implementations
              yield new SwerveSubsystem(
                  new GyroIO() {},
                  new ModuleIO() {},
                  new ModuleIO() {},
                  new ModuleIO() {},
                  new ModuleIO() {});
          };
      superstructure = new Superstructure(drive);

    } else {
      drive = null;
      superstructure = new Superstructure(null);
    }
    robotStateVisualizer = new RobotStateVisualizer(drive, superstructure);

    if (VISION_ENABLED && drive != null) {
      vision =
          switch (MODE) {
            case REAL, SIM ->
                new Vision(
                    drive,
                    drive::getPose,
                    () -> Math.toRadians(drive.getYawRateDegreesPerSec()),
                    () -> {
                      var speeds = drive.getRobotRelativeSpeeds();
                      return Math.hypot(speeds.vx, speeds.vy);
                    },
                    LEFT_CAM_ENABLED
                        ? (IS_LIMELIGHT
                            ? MODE.equals(GlobalConstants.RobotMode.REAL)
                                ? (new AprilTagVisionIOLimelight(LEFT_CAM_CONSTANTS, drive))
                                : (new VisionIOSim(
                                    LEFT_CAM_CONSTANTS,
                                    drive::getPose,
                                    mapleDriveSimulation::getSimulatedDriveTrainPose))
                            : new AprilTagVisionIONorthstar(
                                LEFT_CAM_CONSTANTS, LEFT_CAM_NORTHSTAR_CONFIG, drive))
                        : new VisionIO() {},
                    RIGHT_CAM_ENABLED
                        ? (IS_LIMELIGHT
                            ? MODE.equals(GlobalConstants.RobotMode.REAL)
                                ? (new AprilTagVisionIOLimelight(RIGHT_CAM_CONSTANTS, drive))
                                : (new VisionIOSim(
                                    RIGHT_CAM_CONSTANTS,
                                    drive::getPose,
                                    mapleDriveSimulation::getSimulatedDriveTrainPose))
                            : new AprilTagVisionIONorthstar(
                                RIGHT_CAM_CONSTANTS, RIGHT_CAM_NORTHSTAR_CONFIG, drive))
                        : new VisionIO() {},
                    MIDDLE_RIGHT_CAM_ENABLED
                        ? (IS_LIMELIGHT
                            ? MODE.equals(GlobalConstants.RobotMode.REAL)
                                ? (new AprilTagVisionIOLimelight(MIDDLE_RIGHT_CAM_CONSTANTS, drive))
                                : (new VisionIOSim(
                                    MIDDLE_RIGHT_CAM_CONSTANTS,
                                    drive::getPose,
                                    mapleDriveSimulation::getSimulatedDriveTrainPose))
                            : new AprilTagVisionIONorthstar(
                                MIDDLE_RIGHT_CAM_CONSTANTS,
                                MIDDLE_RIGHT_CAM_NORTHSTAR_CONFIG,
                                drive))
                        : new VisionIO() {});
            default -> new Vision(drive, new VisionIO() {}, new VisionIO() {});
          };
    } else vision = null;

    if (drive != null) {
      drive.setOdometryResetListener(this::handleOdometryReset);
    }

    if (DRIVETRAIN_ENABLED && drive != null) {
      characterizationChooser.add(
          "Drive | SysId (Full Routine)", drive.sysIdRoutine().ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Wheel Radius Characterization",
          DriveCommands.wheelRadiusCharacterization(drive).ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Wheel Radius Characterization + Save",
          DriveCommands.wheelRadiusCharacterization(drive, true).ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Clear Saved Wheel Radius",
          DriveCommands.clearSavedWheelRadius().ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Capture Module Zero Offsets",
          DriveCommands.captureModuleZeroOffsets(drive).ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Capture FL Zero Offset",
          DriveCommands.captureModuleZeroOffset(drive, 0, "FL").ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Capture FR Zero Offset",
          DriveCommands.captureModuleZeroOffset(drive, 1, "FR").ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Capture BL Zero Offset",
          DriveCommands.captureModuleZeroOffset(drive, 2, "BL").ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Capture BR Zero Offset",
          DriveCommands.captureModuleZeroOffset(drive, 3, "BR").ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Clear Module Zero Offsets",
          DriveCommands.clearModuleZeroOffsets(drive).ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Clear FL Zero Offset",
          DriveCommands.clearModuleZeroOffset(drive, 0, "FL").ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Clear FR Zero Offset",
          DriveCommands.clearModuleZeroOffset(drive, 1, "FR").ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Clear BL Zero Offset",
          DriveCommands.clearModuleZeroOffset(drive, 2, "BL").ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Clear BR Zero Offset",
          DriveCommands.clearModuleZeroOffset(drive, 3, "BR").ignoringDisable(true));
      characterizationChooser.add(
          "Drive | Feedforward Characterization",
          DriveCommands.feedforwardCharacterization(drive).ignoringDisable(true));
      characterizationChooser.add(
          "Drive | SysId (Quasistatic Forward)",
          drive.sysIdQuasistatic(SysIdRoutine.Direction.FORWARD).ignoringDisable(true));
      characterizationChooser.add(
          "Drive | SysId (Quasistatic Reverse)",
          drive.sysIdQuasistatic(SysIdRoutine.Direction.REVERSE).ignoringDisable(true));
      characterizationChooser.add(
          "Drive | SysId (Dynamic Forward)",
          drive.sysIdDynamic(SysIdRoutine.Direction.FORWARD).ignoringDisable(true));
      characterizationChooser.add(
          "Drive | SysId (Dynamic Reverse)",
          drive.sysIdDynamic(SysIdRoutine.Direction.REVERSE).ignoringDisable(true));
      characterizationChooser.add(
          "Turn | SysId (Full Routine)", drive.sysIdTurnRoutine().ignoringDisable(true));
      characterizationChooser.add(
          "Turn | SysId (Quasistatic Forward)",
          drive.sysIdTurnQuasistatic(SysIdRoutine.Direction.FORWARD).ignoringDisable(true));
      characterizationChooser.add(
          "Turn | SysId (Quasistatic Reverse)",
          drive.sysIdTurnQuasistatic(SysIdRoutine.Direction.REVERSE).ignoringDisable(true));
      characterizationChooser.add(
          "Turn | SysId (Dynamic Forward)",
          drive.sysIdTurnDynamic(SysIdRoutine.Direction.FORWARD).ignoringDisable(true));
      characterizationChooser.add(
          "Turn | SysId (Dynamic Reverse)",
          drive.sysIdTurnDynamic(SysIdRoutine.Direction.REVERSE).ignoringDisable(true));
    }

    Logger.recordOutput("drive/test", DriveCommands.getTest().get());

    configureDriverButtonBindings();
    configurePathPlannerAutonomous();
    configurePathPlannerTelemetry();
    createPathPlannerRobotConfig();

    superstructure.setAutoStartPoseSupplier(Optional::empty);
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link org.wpilib.command2.button.CommandGenericHID}'s
   * subclasses for {@link CommandGamepad Gamepad} gamepads or {@link
   * org.wpilib.command2.button.CommandJoystick Flight joysticks}.
   */
  private void configureDriverButtonBindings() {
    if (DRIVETRAIN_ENABLED && drive != null) {
      // Default command, normal field-relative drive
      drive.setDefaultCommand(
          DriveCommands.joystickDriveCommand(
              drive, driver.getYAxis(), driver.getXAxis(), driver.getRotAxis()));

      Command resetOdometryCmd =
          Commands.runOnce(
              () -> {
                if (drive == null) {
                  return;
                }
                var alliance = MatchState.getAlliance();
                if (alliance.isEmpty()) {
                  Logger.recordOutput("Odometry/AllianceZero/Failed", true);
                  Logger.recordOutput("Odometry/AllianceZero/Reason", "ALLIANCE_UNKNOWN");
                  return;
                }
                drive.zeroGyroAndOdometryToAllianceWall(alliance.get());
              },
              drive);
      driver.resetOdometry().onTrue(resetOdometryCmd.ignoringDisable(true));
    }
  }

  private void configurePathPlannerAutonomous() {
    AutoCommands.registerAutoCommands(superstructure, drive);
    if (drive == null) {
      return;
    }
    try {
      RobotConfig robotConfig = RobotConfig.fromGUISettings();
      AutoBuilder.configure(
          drive::getPose,
          pose -> resetRobotToPose(pose, MODE == GlobalConstants.RobotMode.SIM),
          drive::getRobotRelativeSpeeds,
          drive::runVelocity,
          new PPHolonomicDriveController(new PIDConstants(5.0), new PIDConstants(5.0)),
          robotConfig,
          () -> MatchState.getAlliance().orElse(Alliance.BLUE) == Alliance.RED,
          drive);
    } catch (IOException | ParseException ex) {
      DriverStationErrors.reportError(
          "Failed to configure PathPlanner autonomous: " + ex.getMessage(), ex.getStackTrace());
    }
  }

  private void configurePathPlannerTelemetry() {
    if (drive == null) {
      return;
    }

    PathPlannerLogging.setLogCurrentPoseCallback(
        pose -> Logger.recordOutput("PathPlanner/CurrentPose", pose));
    PathPlannerLogging.setLogTargetPoseCallback(
        pose -> Logger.recordOutput("PathPlanner/TargetPose", pose));
    PathPlannerLogging.setLogActivePathCallback(
        poses -> Logger.recordOutput("PathPlanner/ActivePath", poses.toArray(Pose2d[]::new)));
  }

  static RobotConfig createPathPlannerRobotConfig() {
    ModuleConfig moduleConfig =
        new ModuleConfig(
            SwerveConstants.getWheelRadiusMeters(),
            SwerveConstants.MAX_LINEAR_SPEED,
            SwerveConstants.WHEEL_FRICTION_COEFF,
            SwerveConstants.DRIVE_GEARBOX.withReduction(SwerveConstants.KRAKEN_DRIVE_GEAR_RATIO),
            SwerveConstants.KRAKEN_DRIVE_CURRENT_LIMIT,
            1);
    return new RobotConfig(
        SwerveConstants.ROBOT_MASS,
        SwerveConstants.ROBOT_INERTIA,
        moduleConfig,
        SwerveConstants.MODULE_TRANSLATIONS);
  }

  public Command getAutonomousCommand() {
    if (!AUTONOMOUS_ENABLED) return null;
    Command selected = null;
    superstructure.setAutonomousHoldEnabled(selected == null);
    return selected;
  }

  public void applyQueuedAutonomousStartPose() {
    if (!AUTONOMOUS_ENABLED || drive == null) {
      return;
    }

    getQueuedAutonomousStartPose()
        .ifPresent(pose -> {
          resetRobotToPose(pose, MODE == GlobalConstants.RobotMode.SIM);
          Logger.recordOutput("Autonomous/QueuedStartPoseApplied", pose);
        });
  }

  public Command getCharacterizationCommand() {
    Command selected = characterizationChooser.get();
    return selected == characterizationIdleCommand ? null : selected;
  }

  public Command getDriveSysIdCommand() {
    if (!DRIVETRAIN_ENABLED || drive == null) {
      return Commands.none();
    }
    return drive.sysIdRoutine().ignoringDisable(true);
  }

  public void resetSimulationField() {
    if (MODE != GlobalConstants.RobotMode.SIM || driveSimulation == null || drive == null) return;

    resetRobotToPose(new Pose2d(3, 3, new Rotation2d()), true);
  }

  /** Auto-zero gyro/odometry once when disabled and alliance is known. */
  public void tryAutoZeroOdometryToAllianceWall() {
    if (autoAllianceZeroed || drive == null) {
      return;
    }
    if (!RobotState.isDisabled()) {
      return;
    }
    Optional<Alliance> alliance = MatchState.getAlliance();
    if (alliance.isEmpty()) {
      return;
    }
    drive.zeroGyroAndOdometryToAllianceWall(alliance.get());
    autoAllianceZeroed = true;
    Logger.recordOutput("Odometry/AutoAllianceZeroed", true);
  }

  private void handleOdometryReset() {
    if (vision == null) {
      return;
    }
    vision.resetPoseHistory();
    vision.suppressVisionForSeconds(ODOMETRY_RESET_VISION_SUPPRESS_SECONDS);
  }

  public void setTeleopState() {
    superstructure.setAutonomousHoldEnabled(false);
    superstructure.setAutoStateEnabled(true);
  }

  public void periodic() {
    if (drive != null && MODE != GlobalConstants.RobotMode.REPLAY) {
      PPLibTelemetry.setCurrentPose(drive.getPose());
    }
    robotStateVisualizer.periodic();
  }

  private Optional<Pose2d> getQueuedAutonomousStartPose() {
    return Optional.empty();
  }

  private void resetRobotToPose(Pose2d pose, boolean resetSimulationField) {
    if (drive == null || pose == null) {
      return;
    }

    if (resetSimulationField && MODE == GlobalConstants.RobotMode.SIM && driveSimulation != null) {
      driveSimulation.resetState(pose, new ChassisVelocities());
      SimulatedArena.getInstance().resetFieldForAuto();
      robotStateVisualizer.reset();
    }

    drive.resetOdometry(pose, true);
  }

  private static CommandableDriveSimulationAdapter requireCommandableDriveSimulation(
      DriveSimulationAdapter driveSimulation) {
    if (driveSimulation instanceof CommandableDriveSimulationAdapter commandableDriveSimulation) {
      return commandableDriveSimulation;
    }
    throw new IllegalStateException("Selected GriffinSim backend does not expose command hooks.");
  }

  private static TerrainAwareSwerveSimulation requireMapleTerrainAwareSimulation(
      DriveSimulationAdapter driveSimulation) {
    if (driveSimulation instanceof TerrainAwareSwerveSimulation terrainAwareDriveSimulation) {
      return terrainAwareDriveSimulation;
    }
    throw new IllegalStateException(
        "Current SIM IO wiring still requires the Maple-backed TerrainAwareSwerveSimulation.");
  }

  @Override
  public void close() {
    CommandScheduler.getInstance().cancelAll();
    if (swerveConfigurationWorker != null) swerveConfigurationWorker.close();
  }
}
