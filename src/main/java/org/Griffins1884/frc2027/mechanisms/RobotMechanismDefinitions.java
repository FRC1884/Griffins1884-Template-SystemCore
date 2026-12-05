package org.Griffins1884.frc2027.mechanisms;

import com.ctre.phoenix6.CANBus;
import java.util.EnumSet;
import java.util.List;
import java.util.Set;
import org.Griffins1884.frc2027.GlobalConstants;

/**
 * Repo-specific mechanism catalog for the current non-drivetrain, non-vision systems.
 *
 * <p>These definitions are the migration target for the old generic family classes and the config
 * source for future dashboard/debug tooling.
 */
public final class RobotMechanismDefinitions {
  private static final Set<MechanismTelemetry.Signal> fullTelemetry =
      EnumSet.allOf(MechanismTelemetry.Signal.class);
  private static final Set<MechanismDefinition.Capability> standardCapabilities =
      MechanismDefinition.MechanismConfig.capabilities(
          MechanismDefinition.Capability.OPEN_LOOP,
          MechanismDefinition.Capability.CLOSED_LOOP,
          MechanismDefinition.Capability.CHARACTERIZATION);

  // Create Mechanism Definitions using MechanismDefinition.java then add them to allDefinitions (if
  // applicable)

  private static final List<MechanismDefinition> allDefinitions = List.of();

  private RobotMechanismDefinitions() {}

  public static List<MechanismDefinition> all() {
    return allDefinitions;
  }

  public static MechanismDefinition forKey(String key) {
    for (MechanismDefinition definition : allDefinitions) {
      if (definition.key().equalsIgnoreCase(key)) {
        return definition;
      }
    }
    throw new IllegalArgumentException("Unknown mechanism key: " + key);
  }

  private static MechanismDefinition.TelemetryConfig fullTelemetry() {
    return new MechanismDefinition.TelemetryConfig(fullTelemetry, fullTelemetry, true, true);
  }

  private static MechanismDefinition.MechanismConfig mechanismConfig(
      MechanismDefinition.MotorGroupConfig motorGroup,
      MechanismDefinition.ClosedLoopConfig closedLoop,
      MechanismDefinition.KrakenFeatureConfig krakenFeatures) {
    return new MechanismDefinition.MechanismConfig(
        motorGroup, closedLoop, krakenFeatures, standardCapabilities);
  }

  private static MechanismDefinition.MotorConfig motor(
      int canId,
      boolean inverted,
      MechanismDefinition.FollowerMode followerMode,
      int currentLimitAmps) {
    return new MechanismDefinition.MotorConfig(
        canId, inverted, followerMode, currentLimitAmps, currentLimitAmps, 1.0, -1.0);
  }

  private static MechanismDefinition.MotorGroupConfig motorGroup(
      MechanismDefinition.MotorControllerType controllerType,
      String canBus,
      List<MechanismDefinition.MotorConfig> motors,
      double gearRatio,
      MechanismDefinition.FeedbackSensorType feedbackSensorType,
      MechanismDefinition.NeutralMode neutralMode,
      double voltageCompSaturationVolts,
      double openLoopRampSeconds,
      double closedLoopRampSeconds,
      MechanismDefinition.SoftLimitConfig softLimits) {
    return new MechanismDefinition.MotorGroupConfig(
        controllerType,
        canBus,
        motors,
        0,
        gearRatio,
        feedbackSensorType,
        neutralMode,
        true,
        voltageCompSaturationVolts,
        openLoopRampSeconds,
        closedLoopRampSeconds,
        softLimits);
  }

  private static MechanismDefinition.ClosedLoopConfig closedLoop(
      GlobalConstants.Gains gains,
      double positionTolerance,
      double velocityTolerance,
      double maxVoltage) {
    return closedLoop(gains, positionTolerance, velocityTolerance, maxVoltage, null);
  }

  private static MechanismDefinition.ClosedLoopConfig closedLoop(
      GlobalConstants.Gains gains,
      double positionTolerance,
      double velocityTolerance,
      double maxVoltage,
      MechanismDefinition.MotionProfileConfig motionProfile) {
    return new MechanismDefinition.ClosedLoopConfig(
        new MechanismDefinition.PIDConfig(gains.kP().get(), gains.kI().get(), gains.kD().get()),
        new MechanismDefinition.FeedforwardConfig(
            gains.kS().get(), gains.kG().get(), gains.kV().get(), gains.kA().get()),
        motionProfile,
        positionTolerance,
        velocityTolerance,
        maxVoltage);
  }

  private static MechanismDefinition.NeutralMode neutralMode(boolean brakeEnabled) {
    return brakeEnabled
        ? MechanismDefinition.NeutralMode.BRAKE
        : MechanismDefinition.NeutralMode.COAST;
  }

  private static MechanismDefinition.SoftLimitConfig softLimitsDisabled() {
    return softLimits(false, 0.0, 0.0);
  }

  private static MechanismDefinition.SoftLimitConfig softLimits(
      boolean enabled, double min, double max) {
    return new MechanismDefinition.SoftLimitConfig(enabled, min, max);
  }

  private static MechanismDefinition.SimulationConfig simulation(
      double reduction, double momentOfInertia, boolean gravityAware) {
    return new MechanismDefinition.SimulationConfig(
        true, reduction, momentOfInertia, gravityAware, true);
  }

  private static String canBusName(CANBus bus) {
    return bus.getName();
  }
}
