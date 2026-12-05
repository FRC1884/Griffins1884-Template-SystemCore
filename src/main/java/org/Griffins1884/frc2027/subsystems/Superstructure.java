package org.Griffins1884.frc2027.subsystems;

import static org.Griffins1884.frc2027.Config.Subsystems.*;

import java.util.Optional;
import java.util.function.Supplier;
import lombok.Getter;
import org.Griffins1884.frc2027.GlobalConstants;
import org.Griffins1884.frc2027.subsystems.groups.Arms;
import org.Griffins1884.frc2027.subsystems.groups.Elevators;
import org.Griffins1884.frc2027.subsystems.groups.Rollers;
import org.Griffins1884.frc2027.subsystems.swerve.SwerveSubsystem;
import org.Griffins1884.frc2027.util.AllianceFlipUtil;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.networktables.LoggedNetworkChooser;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import org.wpilib.command2.SubsystemBase;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.math.geometry.Pose2d;

public class Superstructure extends SubsystemBase {
  public enum SuperState {
    IDLING
  } // Populate with things that the robot can do

  public record StateRequestResult(boolean accepted, String reason) {}

  private final SwerveSubsystem drive;

  private final LoggedNetworkChooser<SuperState> stateChooser =
      new LoggedNetworkChooser<>("Superstructure State");

  @Getter private SuperState requestedState = SuperState.IDLING;
  @Getter private SuperState currentState = SuperState.IDLING;
  private boolean stateOverrideActive = false;
  private boolean autoStateEnabled = true;
  private boolean autonomousHoldEnabled = false;
  private SuperState lastChooserSelection = null;
  private boolean manualControlActive = false;
  private boolean wasTeleopEnabled = false;
  private boolean wasAutonomousEnabled = false;

  private Supplier<Optional<Pose2d>> autoStartPoseSupplier = Optional::empty;

  private final Rollers rollers = new Rollers();
  @Getter private final Elevators elevators = new Elevators();
  @Getter private final Arms arms = new Arms();

  private static final double SYS_ID_IDLE_WAIT_SECONDS = 0.5;

  public Superstructure(SwerveSubsystem drive) {
    this.drive = drive;

    configureStateChooser();
  }

  public Command setSuperStateCmd(SuperState stateRequest) {
    return Commands.runOnce(() -> requestState(stateRequest));
  }

  public void setAutoStateEnabled(boolean enabled) {
    autoStateEnabled = enabled;
    if (enabled) {
      clearStateOverride();
    }
  }

  public void setAutonomousHoldEnabled(boolean enabled) {
    autonomousHoldEnabled = enabled;
  }

  public void clearStateOverride() {
    stateOverrideActive = false;
  }

  public void toggleManualControl() {
    manualControlActive = !manualControlActive;
  }

  public boolean isTeleopOverrideActive() {
    return RobotState.isTeleopEnabled() && stateOverrideActive;
  }

  public boolean isDriverControllerControlActive() {
    return RobotState.isTeleopEnabled() && !stateOverrideActive;
  }

  public StateRequestResult requestStateFromDashboard(SuperState state) {
    return requestState(state);
  }

  public StateRequestResult requestState(SuperState state) {
    if (state == null) {
      return new StateRequestResult(false, "Invalid state");
    }
    String rejectReason = getDashboardRejectReason(state);
    if (rejectReason != null) {
      return new StateRequestResult(false, rejectReason);
    }
    requestStateInternal(state, true);
    return new StateRequestResult(true, "");
  }

  public void setAutoStartPoseSupplier(Supplier<Optional<Pose2d>> supplier) {
    autoStartPoseSupplier = supplier != null ? supplier : Optional::empty;
  }

  private Optional<Pose2d> getAutoStartPose() {
    return autoStartPoseSupplier.get();
  }

  @Override
  public void periodic() {
    SuperState previousState = currentState;
    if (RobotState.isAutonomousEnabled() && autonomousHoldEnabled) {
      Logger.recordOutput("Superstructure/AutoState", "AUTONOMOUS_HOLD");
      Logger.recordOutput("Superstructure/State", currentState.toString());
      Logger.recordOutput("Superstructure/RequestedState", requestedState.toString());
      Logger.recordOutput("Superstructure/AutoStateEnabled", autoStateEnabled);
      Logger.recordOutput("Superstructure/InAllianceZone", isInAllianceZone());
      return;
    }
    if (RobotState.isTeleopEnabled()) {
      if (stateOverrideActive) {
        if (requestedState != currentState) {
          enterState(requestedState);
          currentState = requestedState;
        }
        applyState(currentState);
        Logger.recordOutput("Superstructure/AutoState", "TELEOP_OVERRIDE");
      } else {
        currentState = computeTeleopState();
        requestedState = currentState;
        applyTeleopControl();
        Logger.recordOutput("Superstructure/AutoState", "TELEOP_DRIVER_CONTROL");
      }
    } else {
      updateRequestedStateFromChooser();
      if (autoStateEnabled && !stateOverrideActive) {
        SuperState autoState = computeAutoState();
        if (autoState != null) {
          requestStateInternal(autoState, false);
        }
        Logger.recordOutput(
            "Superstructure/AutoState", autoState != null ? autoState.toString() : "UNKNOWN");
      }
      if (requestedState != currentState) {
        enterState(requestedState);
        currentState = requestedState;
      }
      applyState(currentState);
    }

    Logger.recordOutput("Superstructure/State", currentState.toString());
    Logger.recordOutput("Superstructure/RequestedState", requestedState.toString());
    Logger.recordOutput("Superstructure/AutoStateEnabled", autoStateEnabled);
    Logger.recordOutput("Superstructure/InAllianceZone", isInAllianceZone());
  }

  public void registerSuperstructureCharacterization(
      Supplier<LoggedNetworkChooser<Command>> autoChooser) {
    LoggedNetworkChooser<Command> chooser = autoChooser.get();
    if (chooser == null) {
      return;
    }
    // add calls to sysIDQuasistatic and Dynamic
  }

  private void configureStateChooser() {
    stateChooser.addDefault("Idling", SuperState.IDLING);
  }

  private void updateRequestedStateFromChooser() {
    SuperState selected = stateChooser.get();
    if (selected == null) {
      return;
    }
    if (lastChooserSelection == null) {
      lastChooserSelection = selected;
      return;
    }
    if (selected != lastChooserSelection) {
      lastChooserSelection = selected;
      requestStateInternal(selected, true);
    }
  }

  private SuperState computeAutoState() {
    if (drive == null) {
      return null;
    }
    Pose2d pose = drive.getPose();
    if (pose == null || !Double.isFinite(pose.getX())) {
      return null;
    }
    Optional<Alliance> alliance = MatchState.getAlliance();
    if (alliance.isEmpty()) {
      return null;
    }
    double xBlue =
        alliance.get() == Alliance.RED
            ? GlobalConstants.FieldConstants.fieldLength - pose.getX()
            : pose.getX();
    if (GlobalConstants.isDebugMode()) {
      Logger.recordOutput("Superstructure/AutoXBlue", xBlue);
    }

    if (xBlue < SuperstructureConstants.AUTO_STATE_IDLE_X_MAX_METERS) {
      return SuperState.IDLING;
    }
    return SuperState.IDLING;
  }

  private SuperState computeTeleopState() {
    return SuperState.IDLING;
  }

  private void applyTeleopControl() {
    boolean inAllianceZone = isInAllianceZone();
  }

  private void requestStateInternal(SuperState state, boolean override) {
    requestedState = state;
    if (override) {
      stateOverrideActive = true;
    }
  }

  private String getDashboardRejectReason(SuperState state) {
    // Hook for future interlocks; return null to accept the request.
    return null;
  }

  private void enterState(SuperState state) {}

  private void applyState(SuperState state) {
    switch (state) {
      case IDLING -> applyIdle();
    }
  }

  private void applyIdle() {
    clearIdleOverrides();
  }

  private void clearIdleOverrides() {}

  private void applyTesting() {}

  private static boolean isValidPose(Pose2d pose) {
    return pose != null
        && Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians());
  }

  public boolean isInAllianceZone() {
    if (drive == null) {
      return false;
    }
    Pose2d pose = drive.getPose();
    if (pose == null || !Double.isFinite(pose.getX())) {
      return false;
    }
    Optional<Alliance> alliance = AllianceFlipUtil.resolveAlliance(pose);
    double xBlue;
    if (alliance.isPresent()) {
      xBlue =
          alliance.get() == Alliance.RED
              ? GlobalConstants.FieldConstants.fieldLength - pose.getX()
              : pose.getX();
    } else {
      xBlue = Math.min(pose.getX(), GlobalConstants.FieldConstants.fieldLength - pose.getX());
    }
    return xBlue <= SuperstructureConstants.ALLIANCE_ZONE_MAX_X_METERS.get();
  }

  private Alliance inferAllianceFromPose(Pose2d pose) {
    return pose.getX() <= GlobalConstants.FieldConstants.fieldLength * 0.5
        ? Alliance.BLUE
        : Alliance.RED;
  }

  private void addSysIdOptions(
      LoggedNetworkChooser<Command> chooser,
      String name,
      Command quasistaticForward,
      Command quasistaticReverse,
      Command dynamicForward,
      Command dynamicReverse) {
    Command qForwardFull = quasistaticForward.asProxy();
    Command qReverseFull = quasistaticReverse.asProxy();
    Command dForwardFull = dynamicForward.asProxy();
    Command dReverseFull = dynamicReverse.asProxy();
    chooser.add(
        name + " | SysId (Full Routine)",
        sysIdRoutine(name, qForwardFull, qReverseFull, dForwardFull, dReverseFull));
    chooser.add(
        name + " | SysId (Quasistatic Forward)",
        sysIdSingle(name, "QuasistaticForward", quasistaticForward.asProxy()));
    chooser.add(
        name + " | SysId (Quasistatic Reverse)",
        sysIdSingle(name, "QuasistaticReverse", quasistaticReverse.asProxy()));
    chooser.add(
        name + " | SysId (Dynamic Forward)",
        sysIdSingle(name, "DynamicForward", dynamicForward.asProxy()));
    chooser.add(
        name + " | SysId (Dynamic Reverse)",
        sysIdSingle(name, "DynamicReverse", dynamicReverse.asProxy()));
  }

  private void logSysIdStatus(boolean active, String name, String phase) {
    if (GlobalConstants.isDebugMode()) {
      Logger.recordOutput("Superstructure/SysId/Active", active);
      Logger.recordOutput("Superstructure/SysId/Name", name);
      Logger.recordOutput("Superstructure/SysId/Phase", phase);
    }
  }

  private Command sysIdPhase(String name, String phase) {
    return Commands.runOnce(() -> logSysIdStatus(true, name, phase));
  }

  private Command sysIdSingle(String name, String phase, Command command) {
    return command
        .beforeStarting(() -> logSysIdStatus(true, name, phase))
        .finallyDo(interrupted -> logSysIdStatus(false, "NONE", "NONE"))
        .withName(name + "SysId-" + phase);
  }

  private Command sysIdRoutine(
      String name,
      Command quasistaticForward,
      Command quasistaticReverse,
      Command dynamicForward,
      Command dynamicReverse) {
    return Commands.sequence(
            sysIdPhase(name, "QuasistaticForward"),
            quasistaticForward,
            Commands.waitSeconds(SYS_ID_IDLE_WAIT_SECONDS),
            sysIdPhase(name, "QuasistaticReverse"),
            quasistaticReverse,
            Commands.waitSeconds(SYS_ID_IDLE_WAIT_SECONDS),
            sysIdPhase(name, "DynamicForward"),
            dynamicForward,
            Commands.waitSeconds(SYS_ID_IDLE_WAIT_SECONDS),
            sysIdPhase(name, "DynamicReverse"),
            dynamicReverse)
        .finallyDo(interrupted -> logSysIdStatus(false, "NONE", "NONE"))
        .withName(name + "SysIdRoutine");
  }
}
