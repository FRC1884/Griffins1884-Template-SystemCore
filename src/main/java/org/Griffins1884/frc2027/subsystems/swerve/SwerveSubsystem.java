package org.Griffins1884.frc2027.subsystems.swerve;

import static org.Griffins1884.frc2027.GlobalConstants.RobotMode.SIM;
import static org.wpilib.units.Units.*;

import java.util.UUID;
import java.util.concurrent.locks.Lock;
import java.util.concurrent.locks.ReentrantLock;
import java.util.function.Consumer;
import java.util.function.DoubleSupplier;
import lombok.Getter;
import org.Griffins1884.frc2027.CanIDConstants;
import org.Griffins1884.frc2027.GlobalConstants;
import org.Griffins1884.frc2027.commands.AlignConstants;
import org.Griffins1884.frc2027.runtime.RuntimeModeManager;
import org.Griffins1884.frc2027.subsystems.vision.Vision;
import org.Griffins1884.frc2027.util.LogRollover;
import org.Griffins1884.frc2027.util.RobotLogging;
import org.Griffins1884.frc2027.util.swerve.SwerveSetpoint;
import org.Griffins1884.frc2027.util.swerve.SwerveSetpointGenerator;
import org.littletonrobotics.junction.AutoLogOutput;
import org.littletonrobotics.junction.Logger;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.command2.sysid.SysIdRoutine;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.estimator.SwerveDrivePoseEstimator;
import org.wpilib.math.filter.LinearFilter;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.math.geometry.Twist2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveDriveKinematics;
import org.wpilib.math.kinematics.SwerveModulePosition;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.sysid.SysIdRoutineLog;
import org.wpilib.system.RobotController;
import org.wpilib.system.Timer;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.util.UsageReporting;

public class SwerveSubsystem extends SubsystemBase implements Vision.VisionConsumer {
  private static final double DRIVE_SYS_ID_MAX_VOLTAGE = 40.0;
  private static final double TURN_SYS_ID_MAX_VOLTAGE = 12.0;
  private static final double SYS_ID_IDLE_WAIT_SECONDS = 0.5;

  private long measuredKinematicsCount;
  private ChassisVelocities measuredChassisSpeeds = new ChassisVelocities();

  static final Lock odometryLock = new ReentrantLock();
  private final GyroIO gyroIO;
  private final Object measurementLock = new Object();
  private final GyroIOInputsAutoLogged gyroInputs = new GyroIOInputsAutoLogged();
  private final Module[] modules = new Module[4]; // FL, FR, BL, BR
  private final SysIdRoutine driveSysId;
  private final SysIdRoutine turnSysId;

  @Getter
  private final Alert gyroDisconnectedAlert =
      new Alert(
          "Disconnected Gyro " + UUID.randomUUID(),
          "Disconnected gyro, using kinematics as fallback.",
          Level.HIGH);

  private final SwerveMusicPlayer musicPlayer;
  private double requestedTranslationalMps = 0.0;
  private double requestedOmegaRadPerSec = 0.0;
  private int lastCanTxFullCount = 0;
  private int lastCanReceiveErrorCount = 0;
  private int lastCanTransmitErrorCount = 0;
  private String observerCandidateIssue = "OK";
  private int observerCandidateModule = -1;
  private int observerCandidateLoops = 0;
  private String observerLatchedIssue = "OK";
  private int observerLatchedModule = -1;
  private double observerHoldUntilSec = 0.0;

  @SuppressWarnings("unused")
  private DoubleSupplier controlClock;

  @SuppressWarnings("unused")
  private DoubleSupplier radiusSupplier;

  private long invalidSnapshotCount;

  private SwerveDriveKinematics kinematics =
      new SwerveDriveKinematics(SwerveConstants.MODULE_TRANSLATIONS);
  @Getter private Rotation2d rawGyroRotation = new Rotation2d();
  @Getter private Rotation2d rawestGyroRotation = new Rotation2d();
  private SwerveModulePosition[] lastModulePositions = // For delta tracking
      new SwerveModulePosition[] {
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition(),
        new SwerveModulePosition()
      };
  private SwerveDrivePoseEstimator poseEstimator =
      new SwerveDrivePoseEstimator(kinematics, rawGyroRotation, lastModulePositions, new Pose2d());
  private final SwerveSetpointGenerator krakenSetpointGenerator =
      new SwerveSetpointGenerator(kinematics, SwerveConstants.MODULE_TRANSLATIONS);
  private SwerveSetpoint krakenCurrentSetpoint =
      new SwerveSetpoint(
          new ChassisVelocities(),
          new SwerveModuleVelocity[] {
            new SwerveModuleVelocity(),
            new SwerveModuleVelocity(),
            new SwerveModuleVelocity(),
            new SwerveModuleVelocity()
          });
  private boolean krakenVelocityMode = false;
  private String driveSysIdPhase = "IDLE";
  private boolean driveSysIdActive = false;
  private double driveSysIdLastCompleted = Double.NaN;
  private String driveSysIdLastCompletedPhase = "NONE";
  private String turnSysIdPhase = "IDLE";
  private boolean turnSysIdActive = false;
  private double turnSysIdLastCompleted = Double.NaN;
  private String turnSysIdLastCompletedPhase = "NONE";
  private Runnable odometryResetListener = () -> {};

  private long measuredWheelRadiusRevision = -1;

  private Translation2d fieldAcceleration = new Translation2d();
  private Translation2d lastFieldVelocity = new Translation2d();
  private double lastFieldVelTimestamp = Double.NaN;
  private boolean fieldMotionSampleValid = false;
  private double fieldMotionSampleDtSec = Double.NaN;

  private long discardedSnapshotCount;

  private static final double LOOP_DT_SEC = 0.02;
  private final LinearFilter axFilter = LinearFilter.singlePoleIIR(0.2, LOOP_DT_SEC);
  private final LinearFilter ayFilter = LinearFilter.singlePoleIIR(0.2, LOOP_DT_SEC);

  private final String[] calibrationAngleKeys = new String[4];
  private final String[] calibrationTrimKeys = new String[4];

  private boolean hasLoggedCalibration;
  private double lastLoggedWheelRadiusMeters;
  private double wheelRadiusMeters;
  private final double[] lastLoggedAbsoluteAnglesDeg = new double[4];
  private final double[] lastLoggedZeroTrimRotations = new double[4];

  private int derivedTelemetryCycles;
  private boolean lastTelemetryDebugEnabled;

  private long odometryGeneration;
  private long wheelRadiusRevision;

  public SwerveSubsystem(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO) {
    this(
        gyroIO,
        flModuleIO,
        frModuleIO,
        blModuleIO,
        brModuleIO,
        Timer::getTimestamp,
        SwerveConstants::getWheelRadiusMeters);
  }

  SwerveSubsystem(
      GyroIO gyroIO,
      ModuleIO flModuleIO,
      ModuleIO frModuleIO,
      ModuleIO blModuleIO,
      ModuleIO brModuleIO,
      DoubleSupplier controlClock,
      DoubleSupplier radiusSupplier) {
    this.controlClock = controlClock;
    this.radiusSupplier = radiusSupplier;
    this.gyroIO = gyroIO;
    modules[0] = new Module(flModuleIO, () -> wheelRadiusMeters, 0);
    modules[1] = new Module(frModuleIO, () -> wheelRadiusMeters, 1);
    modules[2] = new Module(blModuleIO, () -> wheelRadiusMeters, 2);
    modules[3] = new Module(brModuleIO, () -> wheelRadiusMeters, 3);

    if (GlobalConstants.MODE != SIM) {
      musicPlayer = new SwerveMusicPlayer(modules, SwerveConstants.SWERVE_MUSIC_FILE);
    } else {
      musicPlayer = null;
    }

    for (int i = 0; i < modules.length; i++) {
      calibrationAngleKeys[i] = "Swerve/Calibration/Module" + i + "/AbsoluteAngleDeg";
      calibrationTrimKeys[i] = "Swerve/Calibration/Module" + i + "/ZeroTrimRotations";
    }

    // Usage reporting for swerve template
    UsageReporting.reportUsage("RobotDrive", "Swerve_AdvantageKit");

    // Start odometry thread
    PhoenixOdometryThread.getInstance().start();

    Consumer<SysIdRoutineLog> sysIdLogCallbackDrive =
        log -> {
          // Log per-module telemetry in linear units (meters, m/s).
          for (int i = 0; i < 4; i++) {
            Module module = modules[i];
            log.motor("DriveM" + i)
                .voltage(Volts.of(module.getDriveVoltage()))
                .linearVelocity(MetersPerSecond.of(module.getVelocityMetersPerSec()))
                .linearPosition(Meters.of(module.getPositionMeters()));
          }
        };

    Consumer<SysIdRoutineLog> sysIdLogCallbackTurn =
        log -> {
          // Log per-module telemetry in angular units (radians, rad/s).
          for (int i = 0; i < 4; i++) {
            Module module = modules[i];
            log.motor("TurnM" + i)
                .voltage(Volts.of(module.getTurnVoltage()))
                .angularVelocity(RadiansPerSecond.of(module.getTurnVelocityRadPerSec()))
                .angularPosition(Radian.of(module.getTurnPositionRad()));
          }
        };

    // Configure drive SysId
    driveSysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Seconds.of(2.5),
                state -> {
                  Logger.recordOutput("Drive/SysIdState", state.toString());
                }),
            new SysIdRoutine.Mechanism(
                voltage -> runDriveSysIdVoltage(voltage.in(Volts)), sysIdLogCallbackDrive, this));

    // Configure turn SysId
    turnSysId =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null,
                null,
                Seconds.of(2.5),
                state -> {
                  Logger.recordOutput("Drive/TurnSysIdState", state.toString());
                }),
            new SysIdRoutine.Mechanism(
                voltage -> runTurnSysIdVoltage(voltage.in(Volts)), sysIdLogCallbackTurn, this));
  }

  public void close() {
    synchronized (measurementLock) {
      PhoenixOdometryThread.getInstance().shutdown();
      for (Module module : modules) {
        module.stop();
        module.close();
      }
      gyroIO.close();
      org.wpilib.command2.CommandScheduler.getInstance().unregisterSubsystem(this);
    }
  }

  long measuredKinematicsCount() {
    return measuredKinematicsCount;
  }

  long invalidSnapshotCount() {
    return invalidSnapshotCount;
  }

  long discardedSnapshotCount() {
    return discardedSnapshotCount;
  }

  public void resetHeadingToAllianceForward(Alliance alliance) {
    Rotation2d heading = getAllianceForwardRotation(alliance);
    resetOdometry(new Pose2d(getPose().getTranslation(), heading), true);
    Logger.recordOutput("Odometry/AllianceForwardReset/HeadingDeg", heading.getDegrees());
    Logger.recordOutput("Odometry/AllianceForwardReset/Alliance", alliance.name());
  }

  public static Rotation2d getAllianceForwardRotation(Alliance alliance) {
    return alliance == Alliance.RED ? Rotation2d.fromDegrees(180.0) : new Rotation2d();
  }

  @Override
  public void periodic() {
    long snapshotGeneration;
    odometryLock.lock();
    try {
      snapshotGeneration = odometryGeneration;
      double timestamp = controlClock.getAsDouble();
      wheelRadiusMeters = radiusSupplier.getAsDouble();
      wheelRadiusRevision = SwerveCalibration.getWheelRadiusRevision();
      gyroIO.updateInputs(gyroInputs, timestamp);
      Logger.processInputs("Swerve/Gyro", gyroInputs);
      for (var module : modules) {
        module.setSysIdActive(driveSysIdActive || turnSysIdActive);
        module.periodic(timestamp);
      }
      measuredChassisSpeeds = kinematics.toChassisVelocities(getModuleStates());
      measuredKinematicsCount++;
      measuredWheelRadiusRevision = SwerveCalibration.getWheelRadiusRevision();
      if (GlobalConstants.isDebugMode()) {
        Logger.recordOutput("Swerve/SysId/DriveLastCompleted", driveSysIdLastCompleted);
        Logger.recordOutput("Swerve/SysId/DriveLastCompletedPhase", driveSysIdLastCompletedPhase);
        Logger.recordOutput("Swerve/SysId/TurnPhase", turnSysIdPhase);
        Logger.recordOutput("Swerve/SysId/TurnActive", turnSysIdActive);
        Logger.recordOutput("Swerve/SysId/TurnLastCompleted", turnSysIdLastCompleted);
        Logger.recordOutput("Swerve/SysId/TurnLastCompletedPhase", turnSysIdLastCompletedPhase);
      }

      Logger.recordOutput("Swerve/SysId/DrivePhase", driveSysIdPhase);
      Logger.recordOutput("Swerve/SysId/DriveActive", driveSysIdActive);

    } finally {
      odometryLock.unlock();
    }

    for (var module : modules) {
      module.updateConfiguration(RobotState.isDisabled());
    }

    // Stop moving when disabled
    if (RobotState.isDisabled()) {
      for (var module : modules) {
        module.stop();
      }
    }

    // Log empty setpoint states when disabled
    if (RobotState.isDisabled()) {
      Logger.recordOutput("SwerveStates/Setpoints", new SwerveModuleVelocity[] {});
      Logger.recordOutput("SwerveStates/SetpointsOptimized", new SwerveModuleVelocity[] {});
    }

    odometryLock.lock();
    try {
      if (snapshotGeneration != odometryGeneration) {
        discardedSnapshotCount++;
      } else {
        // Update odometry
        double[] sampleTimestamps =
            modules[0].getOdometryTimestamps(); // All signals are sampled together
        Rotation2d[] gyroPositions = gyroInputs.odometryYawPositions;

        boolean validSnapshot = sampleTimestamps != null && gyroPositions != null;
        int sampleCount = validSnapshot ? sampleTimestamps.length : 0;
        int gyroSampleCount = validSnapshot ? gyroPositions.length : 0;

        if (sampleCount > 0) {
          for (Module module : modules) {
            double[] timestamps = module.getOdometryTimestamps();
            SwerveModulePosition[] positions = module.getOdometryPositions();

            if (timestamps == null
                || positions == null
                || timestamps.length != sampleCount
                || positions.length != sampleCount) {
              validSnapshot = false;
              break;
            }

            for (int i = 0; i < sampleCount; i++) {
              if (!Double.isFinite(timestamps[i])
                  || Math.abs(timestamps[i] - sampleTimestamps[i]) > 1e-9
                  || positions[i] == null) {
                validSnapshot = false;
                break;
              }
            }

            if (!validSnapshot) {
              break;
            }
          }

          double[] gyroTimestamps = gyroInputs.odometryYawTimestamps;

          if (gyroInputs.connected) {
            if (gyroTimestamps == null || gyroPositions == null) {
              validSnapshot = false;
            } else {
              boolean emptyGyroBatch = gyroTimestamps.length == 0 && gyroPositions.length == 0;

              if (!emptyGyroBatch) {
                if (gyroTimestamps.length != sampleCount || gyroPositions.length != sampleCount) {
                  validSnapshot = false;
                } else {
                  for (int i = 0; i < sampleCount; i++) {
                    if (!Double.isFinite(gyroTimestamps[i])
                        || Math.abs(gyroTimestamps[i] - sampleTimestamps[i]) > 1e-9
                        || gyroPositions[i] == null) {
                      validSnapshot = false;
                      break;
                    }
                  }
                }
              }
            }
          }
        }

        if (validSnapshot) {
          for (int i = 0; i < sampleCount; i++) {
            // Read wheel positions and deltas from each module
            SwerveModulePosition[] modulePositions = new SwerveModulePosition[4];
            SwerveModulePosition[] moduleDeltas = new SwerveModulePosition[4];
            for (int moduleIndex = 0; moduleIndex < 4; moduleIndex++) {
              modulePositions[moduleIndex] = modules[moduleIndex].getOdometryPositions()[i];
              moduleDeltas[moduleIndex] =
                  new SwerveModulePosition(
                      modulePositions[moduleIndex].distance
                          - lastModulePositions[moduleIndex].distance,
                      modulePositions[moduleIndex].angle);
              lastModulePositions[moduleIndex] = modulePositions[moduleIndex];
            }

            // Update gyro angle
            if (gyroInputs.connected) {
              // Use the real gyro angle
              rawestGyroRotation = gyroInputs.yawPosition;
              rawGyroRotation = i < gyroSampleCount ? gyroPositions[i] : rawGyroRotation;
            } else {
              // Use the angle delta from the kinematics and module deltas
              Twist2d twist = kinematics.toTwist2d(moduleDeltas);
              rawGyroRotation = rawGyroRotation.plus(new Rotation2d(twist.dtheta));
            }

            // Apply update
            poseEstimator.updateWithTime(sampleTimestamps[i], rawGyroRotation, modulePositions);
          }
        }
        if (!validSnapshot) {
          invalidSnapshotCount++;
        }
      }
    } finally {
      odometryLock.unlock();
    }

    Pose2d estimatedPose = poseEstimator.getEstimatedPosition();
    if (!isFinitePose(estimatedPose)) {
      Rotation2d safeRotation =
          isValidRotation(rawGyroRotation) ? rawGyroRotation : new Rotation2d();
      poseEstimator.resetPosition(safeRotation, getModulePositions(), new Pose2d());
    }

    double now = Timer.getTimestamp();
    Pose2d pose = getPose();
    ChassisVelocities speeds = getRobotRelativeSpeeds();

    Translation2d currentVelocity =
        new Translation2d(speeds.vx, speeds.vy).rotateBy(pose.getRotation());

    if (!Double.isFinite(lastFieldVelTimestamp)) {
      lastFieldVelTimestamp = now;
      fieldAcceleration = new Translation2d();
      lastFieldVelocity = currentVelocity;
      fieldMotionSampleValid = false;
      fieldMotionSampleDtSec = Double.NaN;
    } else {
      double dt = now - lastFieldVelTimestamp;
      fieldMotionSampleDtSec = dt;
      double maxMotionSpeedMps =
          sanitizePositiveOrInfinite(AlignConstants.TurretAutoAim.MAX_MOTION_SPEED_MPS.get());
      double maxMotionAccelMps2 =
          sanitizePositiveOrInfinite(AlignConstants.TurretAutoAim.MAX_MOTION_ACCEL_MPS2.get());
      if (dt > 1e-4 && dt < 0.25) {
        Translation2d acceleration = currentVelocity.minus(lastFieldVelocity).times(1 / dt);
        double speedNorm = currentVelocity.getNorm();
        double accelNorm = acceleration.getNorm();

        fieldAcceleration =
            new Translation2d(
                axFilter.calculate(acceleration.getX()), ayFilter.calculate(acceleration.getY()));
        fieldMotionSampleValid =
            isFiniteTranslation(currentVelocity)
                && isFiniteTranslation(fieldAcceleration)
                && speedNorm <= maxMotionSpeedMps
                && accelNorm <= maxMotionAccelMps2;
        Logger.recordOutput("Swerve/FieldMotionSpeedInRange", speedNorm <= maxMotionSpeedMps);
        Logger.recordOutput("Swerve/FieldMotionAccelInRange", accelNorm <= maxMotionAccelMps2);
        Logger.recordOutput("Swerve/FieldMotionMaxSpeedMps", maxMotionSpeedMps);
        Logger.recordOutput("Swerve/FieldMotionMaxAccelMps2", maxMotionAccelMps2);
      } else {
        fieldAcceleration = new Translation2d();
        fieldMotionSampleValid = false;
        Logger.recordOutput("Swerve/FieldMotionSpeedInRange", false);
        Logger.recordOutput("Swerve/FieldMotionAccelInRange", false);
        Logger.recordOutput("Swerve/FieldMotionMaxSpeedMps", maxMotionSpeedMps);
        Logger.recordOutput("Swerve/FieldMotionMaxAccelMps2", maxMotionAccelMps2);
      }

      lastFieldVelocity = currentVelocity;
      lastFieldVelTimestamp = now;
    }

    Logger.recordOutput("Swerve/FieldVelocity", currentVelocity);
    Logger.recordOutput("Swerve/FieldAcceleration", fieldAcceleration);
    Logger.recordOutput("Swerve/FieldAccelerationMps2", fieldAcceleration.getNorm());
    Logger.recordOutput("Swerve/FieldMotionSampleValid", fieldMotionSampleValid);
    Logger.recordOutput("Swerve/FieldMotionSampleDtSec", fieldMotionSampleDtSec);
    Logger.recordOutput("Swerve/FieldMotionSampleAgeSec", getFieldMotionSampleAgeSec());

    if (!hasLoggedCalibration
        || Double.compare(wheelRadiusMeters, lastLoggedWheelRadiusMeters) != 0) {
      Logger.recordOutput("Swerve/Calibration/WheelRadiusMeters", wheelRadiusMeters);
      lastLoggedWheelRadiusMeters = wheelRadiusMeters;
    }

    for (int i = 0; i < modules.length; i++) {
      double absoluteAngleDeg = modules[i].getAbsoluteAngle().getDegrees();
      if (!hasLoggedCalibration
          || Double.compare(absoluteAngleDeg, lastLoggedAbsoluteAnglesDeg[i]) != 0) {
        Logger.recordOutput(
            "Swerve/Calibration/Module" + i + "/AbsoluteAngleDeg", absoluteAngleDeg);
        lastLoggedAbsoluteAnglesDeg[i] = absoluteAngleDeg;
      }

      double zeroTrimRotations = modules[i].getZeroTrimRotations();
      if (!hasLoggedCalibration
          || Double.compare(zeroTrimRotations, lastLoggedZeroTrimRotations[i]) != 0) {
        Logger.recordOutput(
            "Swerve/Calibration/Module" + i + "/ZeroTrimRotations", zeroTrimRotations);
        lastLoggedZeroTrimRotations[i] = zeroTrimRotations;
      }
    }
    hasLoggedCalibration = true;

    if (!krakenVelocityMode) {
      krakenCurrentSetpoint = new SwerveSetpoint(getChassisVelocities(), getModuleStates());
    }

    double commandedTranslationalMps =
        Math.hypot(
            krakenCurrentSetpoint.chassisSpeeds().vx, krakenCurrentSetpoint.chassisSpeeds().vy);
    double measuredTranslationalMps =
        Math.hypot(getChassisVelocities().vx, getChassisVelocities().vy);
    double commandedOmega = krakenCurrentSetpoint.chassisSpeeds().omega;
    double measuredOmega = getChassisVelocities().omega;
    double overallSpeedRatio =
        commandedTranslationalMps > 0.15
            ? measuredTranslationalMps / commandedTranslationalMps
            : 1.0;
    int badModule = -1;
    String badReason = "NONE";
    double worstScore = 0.0;
    for (var module : modules) {
      double absSpeedError = Math.abs(module.getSpeedErrorMetersPerSec());
      double absAngleError = Math.abs(module.getAngleErrorRad());
      double ratioPenalty = Math.max(0.0, 0.75 - Math.abs(module.getSpeedRatio()));
      double score = absSpeedError + absAngleError + ratioPenalty;
      String reason = "NONE";
      if (module.isAngleJumpDetected()) {
        score += 5.0;
        reason = "ANGLE_JUMP";
      } else if (Math.abs(module.getSpeedRatio()) < 0.55
          && Math.abs(module.getDesiredSpeedMetersPerSec()) > 0.75) {
        reason = "UNDERSPEED";
      } else if (!Double.isFinite(module.getSpeedRatio())) {
        reason = "INVALID_RATIO";
      }
      if (score > worstScore) {
        worstScore = score;
        badModule = module.getIndex();
        badReason = reason;
      }
    }

    // Adjust based on actual CanPort
    var canStatus = RobotController.getCANStatus(CanIDConstants.CanPorts.SWERVE);
    Logger.recordOutput("Swerve/Debug/CommandedSpeedMps", commandedTranslationalMps);
    Logger.recordOutput("Swerve/Debug/OverallSpeedRatio", overallSpeedRatio);
    Logger.recordOutput("Swerve/Debug/CommandedOmegaRadPerSec", commandedOmega);
    Logger.recordOutput("Swerve/Debug/MeasuredOmegaRadPerSec", measuredOmega);
    Logger.recordOutput("Swerve/Debug/BatteryVoltage", RobotController.getBatteryVoltage());
    Logger.recordOutput("Swerve/Debug/BrownedOut", RobotController.isBrownedOut());
    Logger.recordOutput("Swerve/Debug/CANUtilization", canStatus.percentBusUtilization);
    Logger.recordOutput("Swerve/Debug/CANTxFullCount", canStatus.txFullCount);
    Logger.recordOutput("Swerve/Debug/CANReceiveErrorCount", canStatus.receiveErrorCount);
    Logger.recordOutput("Swerve/Debug/CANTransmitErrorCount", canStatus.transmitErrorCount);
    Logger.recordOutput("Swerve/Debug/BadModule", badModule);
    Logger.recordOutput("Swerve/Debug/BadModuleReason", badReason);
    Logger.recordOutput("Swerve/Debug/BadModuleScore", worstScore);

    boolean debug = RuntimeModeManager.isDebugEnabled();
    if (debug != lastTelemetryDebugEnabled) {
      derivedTelemetryCycles = 0;
      lastTelemetryDebugEnabled = debug;
    }

    boolean publishDerivedTelemetry =
        derivedTelemetryCycles % 5 == 0 || debug || driveSysIdActive || turnSysIdActive;
    derivedTelemetryCycles++;

    if (publishDerivedTelemetry) {
      Logger.recordOutput("Swerve/FieldVelocityMps", currentVelocity.getNorm());
      Logger.recordOutput("Swerve/Debug/MeasuredSpeedMps", measuredTranslationalMps);
    }

    updateObserver(
        commandedTranslationalMps,
        measuredTranslationalMps,
        overallSpeedRatio,
        badModule,
        badReason,
        commandedOmega,
        measuredOmega);

    // Update gyro alert
    gyroDisconnectedAlert.set(!gyroInputs.connected && GlobalConstants.MODE != SIM);
  }

  private static String moduleName(int moduleIndex) {
    return switch (moduleIndex) {
      case 0 -> "FL";
      case 1 -> "FR";
      case 2 -> "BL";
      case 3 -> "BR";
      default -> "NONE";
    };
  }

  private void updateObserver(
      double commandedTranslationalMps,
      double measuredTranslationalMps,
      double overallSpeedRatio,
      int badModule,
      String badReason,
      double commandedOmega,
      double measuredOmega) {
    var canStatus = RobotController.getCANStatus(CanIDConstants.CanPorts.SWERVE);
    int canErrorDelta =
        (canStatus.txFullCount - lastCanTxFullCount)
            + (canStatus.receiveErrorCount - lastCanReceiveErrorCount)
            + (canStatus.transmitErrorCount - lastCanTransmitErrorCount);
    lastCanTxFullCount = canStatus.txFullCount;
    lastCanReceiveErrorCount = canStatus.receiveErrorCount;
    lastCanTransmitErrorCount = canStatus.transmitErrorCount;

    boolean commandedFast = requestedTranslationalMps > 1.5;
    boolean slowdown = commandedFast && overallSpeedRatio < 0.75;
    boolean softwareLimit =
        commandedFast && commandedTranslationalMps < requestedTranslationalMps * 0.8;

    String candidateIssue = "OK";
    int candidateModule = -1;

    if (RobotController.isBrownedOut() || RobotController.getBatteryVoltage() < 6.8) {
      candidateIssue = "BROWNOUT";
    } else if (canErrorDelta > 0 && (slowdown || commandedFast)) {
      candidateIssue = "CAN_OR_COMMS";
    } else {
      for (var module : modules) {
        if (module.isAngleJumpDetected()) {
          candidateIssue = "ANGLE_SENSOR";
          candidateModule = module.getIndex();
          break;
        }
      }
      if ("OK".equals(candidateIssue) && softwareLimit) {
        candidateIssue = "SOFTWARE_LIMIT";
      } else if ("OK".equals(candidateIssue)
          && slowdown
          && badModule >= 0
          && "UNDERSPEED".equals(badReason)) {
        candidateIssue = "MODULE_SLOW";
        candidateModule = badModule;
      } else if ("OK".equals(candidateIssue) && slowdown) {
        candidateIssue = "UNKNOWN";
      }
    }

    if (candidateIssue.equals(observerCandidateIssue)
        && candidateModule == observerCandidateModule) {
      observerCandidateLoops++;
    } else {
      observerCandidateIssue = candidateIssue;
      observerCandidateModule = candidateModule;
      observerCandidateLoops = "OK".equals(candidateIssue) ? 0 : 1;
    }

    double nowSec = Timer.getTimestamp();
    if (!"OK".equals(candidateIssue) && observerCandidateLoops >= 5) {
      observerLatchedIssue = candidateIssue;
      observerLatchedModule = candidateModule;
      observerHoldUntilSec = nowSec + 0.25;
    } else if ("OK".equals(candidateIssue) && nowSec >= observerHoldUntilSec) {
      observerLatchedIssue = "OK";
      observerLatchedModule = -1;
    }

    boolean issueActive = !"OK".equals(observerLatchedIssue);
    Logger.recordOutput("Swerve/Observer/IssueActive", issueActive);
    Logger.recordOutput("Swerve/Observer/Issue", observerLatchedIssue);
    Logger.recordOutput("Swerve/Observer/IssueModule", observerLatchedModule);
    Logger.recordOutput("Swerve/Observer/IssueModuleName", moduleName(observerLatchedModule));
    Logger.recordOutput("Swerve/Observer/RequestedSpeedMps", requestedTranslationalMps);
    Logger.recordOutput("Swerve/Observer/RequestedOmegaRadPerSec", requestedOmegaRadPerSec);
    Logger.recordOutput("Swerve/Observer/CommandedSpeedMps", commandedTranslationalMps);
    Logger.recordOutput("Swerve/Observer/MeasuredSpeedMps", measuredTranslationalMps);
    Logger.recordOutput("Swerve/Observer/OverallSpeedRatio", overallSpeedRatio);
    Logger.recordOutput("Swerve/Observer/CommandedOmegaRadPerSec", commandedOmega);
    Logger.recordOutput("Swerve/Observer/MeasuredOmegaRadPerSec", measuredOmega);
    Logger.recordOutput("Swerve/Observer/CanErrorDelta", canErrorDelta);
    Logger.recordOutput("Swerve/Observer/BatteryVoltage", RobotController.getBatteryVoltage());
    Logger.recordOutput("Swerve/Observer/BrownedOut", RobotController.isBrownedOut());
    Logger.recordOutput("Swerve/Observer/CandidateIssue", candidateIssue);
    Logger.recordOutput("Swerve/Observer/CandidateModule", candidateModule);
    Logger.recordOutput("Swerve/Observer/CandidateLoops", observerCandidateLoops);
  }

  private void stopAll() {
    for (Module module : modules) {
      module.stop();
    }
  }

  private boolean ensureConfigurationReady() {
    for (Module module : modules) {
      if (!module.getIo().isConfigurationReady()) {
        stopAll();
        return false;
      }
    }
    return true;
  }

  /**
   * Runs the drive at the desired velocity.
   *
   * @param speeds Speeds in meters/sec
   */
  public void runVelocity(ChassisVelocities speeds) {
    if (!ensureConfigurationReady()) return;

    krakenVelocityMode = true;
    requestedTranslationalMps = Math.hypot(speeds.vx, speeds.vy);
    requestedOmegaRadPerSec = speeds.omega;
    ChassisVelocities discreteSpeeds = speeds.discretize(0.02);
    SwerveModuleVelocity[] setpointStatesUnoptimized =
        kinematics.toSwerveModuleVelocities(discreteSpeeds);
    krakenCurrentSetpoint =
        krakenSetpointGenerator.generateSetpoint(
            SwerveConstants.KRAKEN_MODULE_LIMITS_FREE, krakenCurrentSetpoint, discreteSpeeds, 0.02);
    SwerveModuleVelocity[] setpointStates = krakenCurrentSetpoint.moduleStates();

    Logger.recordOutput("SwerveStates/SetpointsUnoptimized", setpointStatesUnoptimized);
    Logger.recordOutput("SwerveStates/Setpoints", setpointStates);
    Logger.recordOutput("SwerveChassisVelocities/Setpoints", krakenCurrentSetpoint.chassisSpeeds());

    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(setpointStates[i]);
    }

    Logger.recordOutput("SwerveStates/SetpointsOptimized", setpointStates);
  }

  /** Runs the drive in a straight line with the specified drive output. */
  public void runCharacterization(double output) {
    if (!ensureConfigurationReady()) return;
    krakenVelocityMode = false;
    for (int i = 0; i < 4; i++) {
      modules[i].runCharacterization(output);
    }
  }

  /** Runs the turn motors open-loop for SysId and tuning. */
  public void runTurnCharacterization(double output) {
    if (!ensureConfigurationReady()) return;
    krakenVelocityMode = false;
    for (int i = 0; i < 4; i++) {
      modules[i].runTurnCharacterization(output);
    }
  }

  private void runDriveSysIdVoltage(double voltage) {
    double clamped = Math.clamp(voltage, -DRIVE_SYS_ID_MAX_VOLTAGE, DRIVE_SYS_ID_MAX_VOLTAGE);
    runCharacterization(clamped);
  }

  private void runTurnSysIdVoltage(double voltage) {
    double clamped = Math.clamp(voltage, -TURN_SYS_ID_MAX_VOLTAGE, TURN_SYS_ID_MAX_VOLTAGE);
    runTurnCharacterization(clamped);
  }

  private void setDriveSysIdPhase(String phase, boolean active) {
    String previousPhase = driveSysIdPhase;
    driveSysIdPhase = phase;
    driveSysIdActive = active;
    if (!active) {
      driveSysIdLastCompletedPhase = previousPhase;
      driveSysIdLastCompleted = Timer.getTimestamp();
    }
  }

  private void setTurnSysIdPhase(String phase, boolean active) {
    String previousPhase = turnSysIdPhase;
    turnSysIdPhase = phase;
    turnSysIdActive = active;
    if (!active) {
      turnSysIdLastCompletedPhase = previousPhase;
      turnSysIdLastCompleted = Timer.getTimestamp();
    }
  }

  public void playSwerveMusic() {
    if (musicPlayer != null) {
      musicPlayer.start();
    }
  }

  public void stopSwerveMusic() {
    if (musicPlayer != null) {
      musicPlayer.stop();
    }
  }

  public void setSwerveMusicVolume(double volume) {
    if (musicPlayer != null) {
      musicPlayer.setVolume(volume);
    }
  }

  public String getDriveSysIdPhase() {
    return driveSysIdPhase;
  }

  public boolean isDriveSysIdActive() {
    return driveSysIdActive;
  }

  public double getDriveSysIdLastCompleted() {
    return driveSysIdLastCompleted;
  }

  public String getDriveSysIdLastCompletedPhase() {
    return driveSysIdLastCompletedPhase;
  }

  public String getTurnSysIdPhase() {
    return turnSysIdPhase;
  }

  public boolean isTurnSysIdActive() {
    return turnSysIdActive;
  }

  public double getTurnSysIdLastCompleted() {
    return turnSysIdLastCompleted;
  }

  public String getTurnSysIdLastCompletedPhase() {
    return turnSysIdLastCompletedPhase;
  }

  /** Stops the drive. */
  public void stop() {
    runVelocity(new ChassisVelocities());
  }

  /**
   * Stops the drive and turns the modules to an X arrangement to resist movement. The modules will
   * return to their normal orientations the next time a nonzero velocity is requested.
   */
  public void stopWithX() {
    if (!ensureConfigurationReady()) return;
    Rotation2d[] headings = new Rotation2d[4];
    for (int i = 0; i < 4; i++) {
      headings[i] = SwerveConstants.MODULE_TRANSLATIONS[i].getAngle().get();
    }
    kinematics.resetHeadings(headings);
    SwerveModuleVelocity[] states = kinematics.toSwerveModuleVelocities(new ChassisVelocities());
    for (int i = 0; i < 4; i++) {
      modules[i].runSetpoint(states[i]);
    }
  }

  /** Returns a command to run a quasistatic test in the specified direction. */
  public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
    String phase = direction == SysIdRoutine.Direction.FORWARD ? "SINGLE_QS_FWD" : "SINGLE_QS_REV";
    Command run =
        Commands.sequence(
            Commands.runOnce(
                () -> {
                  runCharacterization(0.0);
                  setDriveSysIdPhase(phase, true);
                },
                this),
            driveSysIdQuasistaticRaw(direction),
            Commands.runOnce(
                () -> {
                  runCharacterization(0.0);
                  setDriveSysIdPhase("DONE", false);
                },
                this));
    return withFreshSysIdLogs("DriveSysIdQuasistatic", run);
  }

  /** Returns a command to run a dynamic test in the specified direction. */
  public Command sysIdDynamic(SysIdRoutine.Direction direction) {
    String phase =
        direction == SysIdRoutine.Direction.FORWARD ? "SINGLE_DYN_FWD" : "SINGLE_DYN_REV";
    Command run =
        Commands.sequence(
            Commands.runOnce(
                () -> {
                  runCharacterization(0.0);
                  setDriveSysIdPhase(phase, true);
                },
                this),
            driveSysIdDynamicRaw(direction),
            Commands.runOnce(
                () -> {
                  runCharacterization(0.0);
                  setDriveSysIdPhase("DONE", false);
                },
                this));
    return withFreshSysIdLogs("DriveSysIdDynamic", run);
  }

  /** Runs the full SysId routine (quasistatic + dynamic, forward + reverse). */
  public Command sysIdRoutine() {
    Command run =
        Commands.sequence(
            Commands.runOnce(
                () -> {
                  RobotLogging.debug("[SysId] Drive Subsystem - Quasistatic (Forward) starting.");
                  setDriveSysIdPhase("QS_FWD", true);
                },
                this),
            driveSysIdQuasistaticRaw(SysIdRoutine.Direction.FORWARD),
            Commands.waitSeconds(SYS_ID_IDLE_WAIT_SECONDS),
            Commands.runOnce(
                () -> {
                  RobotLogging.debug("[SysId] Drive Subsystem - Quasistatic (Reverse) starting.");
                  setDriveSysIdPhase("QS_REV", true);
                },
                this),
            driveSysIdQuasistaticRaw(SysIdRoutine.Direction.REVERSE),
            Commands.waitSeconds(SYS_ID_IDLE_WAIT_SECONDS),
            Commands.runOnce(
                () -> {
                  RobotLogging.debug("[SysId] Drive Subsystem - Dynamic (Forward) starting.");
                  setDriveSysIdPhase("DYN_FWD", true);
                },
                this),
            driveSysIdDynamicRaw(SysIdRoutine.Direction.FORWARD),
            Commands.waitSeconds(SYS_ID_IDLE_WAIT_SECONDS),
            Commands.runOnce(
                () -> {
                  RobotLogging.debug("[SysId] Drive Subsystem - Dynamic (Reverse) starting.");
                  setDriveSysIdPhase("DYN_REV", true);
                },
                this),
            driveSysIdDynamicRaw(SysIdRoutine.Direction.REVERSE),
            Commands.runOnce(
                () -> {
                  runCharacterization(0.0);
                  setDriveSysIdPhase("DONE", false);
                },
                this));
    return withFreshSysIdLogs("DriveSysIdRoutine", run);
  }

  /** Returns a command to run a steer-motor quasistatic test. */
  public Command sysIdTurnQuasistatic(SysIdRoutine.Direction direction) {
    String phase = direction == SysIdRoutine.Direction.FORWARD ? "SINGLE_QS_FWD" : "SINGLE_QS_REV";
    Command run =
        Commands.sequence(
            Commands.runOnce(
                () -> {
                  runTurnCharacterization(0.0);
                  setTurnSysIdPhase(phase, true);
                },
                this),
            turnSysIdQuasistaticRaw(direction),
            Commands.runOnce(
                () -> {
                  runTurnCharacterization(0.0);
                  setTurnSysIdPhase("DONE", false);
                },
                this));
    return withFreshSysIdLogs("TurnSysIdQuasistatic", run);
  }

  /** Returns a command to run a steer-motor dynamic test. */
  public Command sysIdTurnDynamic(SysIdRoutine.Direction direction) {
    String phase =
        direction == SysIdRoutine.Direction.FORWARD ? "SINGLE_DYN_FWD" : "SINGLE_DYN_REV";
    Command run =
        Commands.sequence(
            Commands.runOnce(
                () -> {
                  runTurnCharacterization(0.0);
                  setTurnSysIdPhase(phase, true);
                },
                this),
            turnSysIdDynamicRaw(direction),
            Commands.runOnce(
                () -> {
                  runTurnCharacterization(0.0);
                  setTurnSysIdPhase("DONE", false);
                },
                this));
    return withFreshSysIdLogs("TurnSysIdDynamic", run);
  }

  /** Runs the full SysId routine for the steer motors. */
  public Command sysIdTurnRoutine() {
    Command run =
        Commands.sequence(
            Commands.runOnce(
                () -> {
                  RobotLogging.debug("[SysId] Turn Subsystem - Quasistatic (Forward) starting.");
                  setTurnSysIdPhase("QS_FWD", true);
                },
                this),
            turnSysIdQuasistaticRaw(SysIdRoutine.Direction.FORWARD),
            Commands.waitSeconds(SYS_ID_IDLE_WAIT_SECONDS),
            Commands.runOnce(
                () -> {
                  RobotLogging.debug("[SysId] Turn Subsystem - Quasistatic (Reverse) starting.");
                  setTurnSysIdPhase("QS_REV", true);
                },
                this),
            turnSysIdQuasistaticRaw(SysIdRoutine.Direction.REVERSE),
            Commands.waitSeconds(SYS_ID_IDLE_WAIT_SECONDS),
            Commands.runOnce(
                () -> {
                  RobotLogging.debug("[SysId] Turn Subsystem - Dynamic (Forward) starting.");
                  setTurnSysIdPhase("DYN_FWD", true);
                },
                this),
            turnSysIdDynamicRaw(SysIdRoutine.Direction.FORWARD),
            Commands.waitSeconds(SYS_ID_IDLE_WAIT_SECONDS),
            Commands.runOnce(
                () -> {
                  RobotLogging.debug("[SysId] Turn Subsystem - Dynamic (Reverse) starting.");
                  setTurnSysIdPhase("DYN_REV", true);
                },
                this),
            turnSysIdDynamicRaw(SysIdRoutine.Direction.REVERSE),
            Commands.runOnce(
                () -> {
                  runTurnCharacterization(0.0);
                  setTurnSysIdPhase("DONE", false);
                },
                this));
    return withFreshSysIdLogs("TurnSysIdRoutine", run);
  }

  private Command withFreshSysIdLogs(String name, Command run) {
    return Commands.runOnce(() -> rollLogsForSysId(name, "start"), this)
        .andThen(run)
        .finallyDo(interrupted -> rollLogsForSysId(name, "end"))
        .withName(name);
  }

  private void rollLogsForSysId(String name, String marker) {
    boolean rolled = LogRollover.roll();
    Logger.recordOutput("Swerve/SysId/" + name + "/LogRoll" + marker, rolled);
    Logger.recordOutput(
        "Swerve/SysId/" + name + "/LogRollStatus" + marker,
        rolled ? "ROLLED" : LogRollover.getStatus());
  }

  private Command driveSysIdQuasistaticRaw(SysIdRoutine.Direction direction) {
    return Commands.runOnce(() -> runCharacterization(0.0), this)
        .andThen(driveSysId.quasistatic(direction));
  }

  private Command driveSysIdDynamicRaw(SysIdRoutine.Direction direction) {
    return Commands.runOnce(() -> runCharacterization(0.0), this)
        .andThen(driveSysId.dynamic(direction));
  }

  private Command turnSysIdQuasistaticRaw(SysIdRoutine.Direction direction) {
    return Commands.runOnce(() -> runTurnCharacterization(0.0), this)
        .andThen(turnSysId.quasistatic(direction));
  }

  private Command turnSysIdDynamicRaw(SysIdRoutine.Direction direction) {
    return Commands.runOnce(() -> runTurnCharacterization(0.0), this)
        .andThen(turnSysId.dynamic(direction));
  }

  /** Returns the module states (turn angles and drive velocities) for all of the modules. */
  @AutoLogOutput(key = "SwerveStates/Measured")
  private SwerveModuleVelocity[] getModuleStates() {
    SwerveModuleVelocity[] states = new SwerveModuleVelocity[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getState();
    }
    return states;
  }

  /** Returns the module positions (turn angles and drive positions) for all of the modules. */
  private SwerveModulePosition[] getModulePositions() {
    SwerveModulePosition[] states = new SwerveModulePosition[4];
    for (int i = 0; i < 4; i++) {
      states[i] = modules[i].getPosition();
    }
    return states;
  }

  /** Returns the measured chassis speeds of the robot. */
  @AutoLogOutput(key = "SwerveChassisVelocities/Measured")
  private ChassisVelocities getChassisVelocities() {
    long revision = SwerveCalibration.getWheelRadiusRevision();
    if (revision != measuredWheelRadiusRevision) {
      odometryLock.lock();
      try {
        revision = SwerveCalibration.getWheelRadiusRevision();
        if (revision != measuredWheelRadiusRevision) {
          wheelRadiusMeters = radiusSupplier.getAsDouble();
          measuredChassisSpeeds = kinematics.toChassisVelocities(getModuleStates());
          measuredKinematicsCount++;
          measuredWheelRadiusRevision = revision;
        }
      } finally {
        odometryLock.unlock();
      }
    }

    return new ChassisVelocities(
        measuredChassisSpeeds.vx, measuredChassisSpeeds.vy, measuredChassisSpeeds.omega);
  }

  public Translation2d getFieldAcceleration() {
    return fieldAcceleration;
  }

  public Translation2d getFieldVelocity() {
    return lastFieldVelocity;
  }

  public boolean isFieldMotionSampleValid() {
    return fieldMotionSampleValid;
  }

  public double getFieldMotionSampleAgeSec() {
    if (!Double.isFinite(lastFieldVelTimestamp)) {
      return Double.POSITIVE_INFINITY;
    }
    return Math.max(0.0, Timer.getTimestamp() - lastFieldVelTimestamp);
  }

  /** Returns the position of each module in radians. */
  public double[] getWheelRadiusCharacterizationPositions() {
    double[] values = new double[4];
    for (int i = 0; i < 4; i++) {
      values[i] = modules[i].getWheelRadiusCharacterizationPosition();
    }
    return values;
  }

  /** Returns the current robot-relative chassis speeds. */
  public ChassisVelocities getRobotRelativeSpeeds() {
    return getChassisVelocities();
  }

  /** Returns the average velocity of the modules in rad/sec. */
  public double getFFCharacterizationVelocity() {
    double output = 0.0;
    for (int i = 0; i < 4; i++) {
      output += modules[i].getFFCharacterizationVelocity() / 4.0;
    }
    return output;
  }

  /** Returns the current odometry pose. */
  @AutoLogOutput(key = "Odometry/Robot")
  public Pose2d getPose() {
    return poseEstimator.getEstimatedPosition();
  }

  /** Returns the current odometry rotation. */
  public Rotation2d getRotation() {
    return getPose().getRotation();
  }

  /** Returns the current yaw rate in degrees per second from the gyro. */
  public double getYawRateDegreesPerSec() {
    return Math.toDegrees(gyroInputs.yawVelocityRadPerSec);
  }

  /**
   * Zeros the gyro and odometry heading to the alliance wall.
   *
   * <p>Red alliance: facing the red wall = 0 degrees. Blue alliance: facing the blue wall = 180
   * degrees (WPI blue field coordinates).
   */
  public void zeroGyroAndOdometryToAllianceWall(Alliance alliance) {
    Rotation2d heading = getAllianceWallFacingRotation(alliance);
    resetOdometry(new Pose2d(getPose().getTranslation(), heading), true);
    Logger.recordOutput("Odometry/AllianceZero/HeadingDeg", heading.getDegrees());
    Logger.recordOutput("Odometry/AllianceZero/Alliance", alliance.name());
  }

  /** Returns the field heading used when the robot is facing its alliance wall. */
  public static Rotation2d getAllianceWallFacingRotation(Alliance alliance) {
    return alliance == Alliance.BLUE ? Rotation2d.fromDegrees(180.0) : new Rotation2d();
  }

  /** Resets the current odometry pose. */
  public void resetOdometry(Pose2d pose) {
    resetOdometry(pose, false);
  }

  /** Registers a callback to run after any odometry reset. */
  public void setOdometryResetListener(Runnable odometryResetListener) {
    this.odometryResetListener = odometryResetListener != null ? odometryResetListener : () -> {};
  }

  public void captureModuleZeroOffsets() {
    for (var module : modules) {
      module.captureZeroTrim();
    }
  }

  public void captureModuleZeroOffset(int moduleIndex) {
    if (moduleIndex < 0 || moduleIndex >= modules.length) {
      return;
    }
    modules[moduleIndex].captureZeroTrim();
  }

  public void clearModuleZeroOffsets() {
    for (var module : modules) {
      module.clearZeroTrim();
    }
  }

  public void clearModuleZeroOffset(int moduleIndex) {
    if (moduleIndex < 0 || moduleIndex >= modules.length) {
      return;
    }
    modules[moduleIndex].clearZeroTrim();
  }

  /**
   * Resets the current odometry pose and optionally aligns the gyro to the provided field heading.
   *
   * @param pose Field-relative pose to reset to.
   * @param resetGyro If true, reset the gyro yaw to pose rotation (field heading).
   */
  public void resetOdometry(Pose2d pose, boolean resetGyro) {
    odometryLock.lock();
    try {
      odometryGeneration++;
      for (Module module : modules) {
        module.getIo().clearOdometrySamples();
      }
      gyroIO.clearOdometrySamples();

      if (resetGyro) {
        gyroIO.resetYaw(pose.getRotation().getDegrees());
        rawGyroRotation = pose.getRotation();
      }

      SwerveModulePosition[] positions = getModulePositions();
      poseEstimator.resetPosition(rawGyroRotation, positions, pose);
      System.arraycopy(positions, 0, lastModulePositions, 0, positions.length);
    } finally {
      odometryLock.unlock();
    }

    odometryResetListener.run();
  }

  /** Adds a new timestamped vision measurement. */
  @Override
  public void accept(
      Pose2d visionRobotPoseMeters,
      double timestampSeconds,
      Matrix<N3, N1> visionMeasurementStdDevs) {
    if (visionRobotPoseMeters == null || visionMeasurementStdDevs == null) {
      return;
    }
    if (!isFinitePose(visionRobotPoseMeters) || !isFiniteMatrix(visionMeasurementStdDevs)) {
      return;
    }

    Pose2d currentPose = poseEstimator.getEstimatedPosition();
    if (!isFinitePose(currentPose)) {
      rawGyroRotation = visionRobotPoseMeters.getRotation();
      poseEstimator.resetPosition(rawGyroRotation, getModulePositions(), visionRobotPoseMeters);
      return;
    }

    poseEstimator.addVisionMeasurement(
        visionRobotPoseMeters, timestampSeconds, visionMeasurementStdDevs);
  }

  private static boolean isFinitePose(Pose2d pose) {
    if (pose == null) {
      return false;
    }
    if (!isFinite(pose.getX()) || !isFinite(pose.getY())) {
      return false;
    }
    return isValidRotation(pose.getRotation());
  }

  private static boolean isValidRotation(Rotation2d rotation) {
    if (rotation == null) {
      return false;
    }
    double cos = rotation.getCos();
    double sin = rotation.getSin();
    if (!isFinite(cos) || !isFinite(sin)) {
      return false;
    }
    return !(Math.abs(cos) < 1e-9 && Math.abs(sin) < 1e-9);
  }

  private static boolean isFiniteMatrix(Matrix<N3, N1> matrix) {
    if (matrix == null) {
      return false;
    }
    for (int row = 0; row < 3; row++) {
      if (!isFinite(matrix.get(row, 0))) {
        return false;
      }
    }
    return true;
  }

  private static boolean isFinite(double value) {
    return Double.isFinite(value);
  }

  private static boolean isFiniteTranslation(Translation2d value) {
    return value != null && isFinite(value.getX()) && isFinite(value.getY());
  }

  private static double sanitizePositiveOrInfinite(double value) {
    if (!Double.isFinite(value) || value <= 0.0) {
      return Double.POSITIVE_INFINITY;
    }
    return value;
  }

  /** Returns the maximum linear speed in meters per sec. */
  public double getMaxLinearSpeedMetersPerSec() {
    return SwerveConstants.MAX_LINEAR_SPEED;
  }

  /** Returns the maximum angular speed in radians per sec. */
  public double getMaxAngularSpeedRadPerSec() {
    return SwerveConstants.MAX_ANGULAR_SPEED;
  }
}
