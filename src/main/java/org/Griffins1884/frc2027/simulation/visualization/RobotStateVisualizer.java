package org.Griffins1884.frc2027.simulation.visualization;

import org.Griffins1884.frc2027.GlobalConstants;
import org.Griffins1884.frc2027.GlobalConstants.RobotMode;
import org.Griffins1884.frc2027.simulation.maple.Rebuilt2026FieldModel;
import org.Griffins1884.frc2027.subsystems.Superstructure;
import org.Griffins1884.frc2027.subsystems.swerve.SwerveSubsystem;
import org.littletonrobotics.junction.Logger;
import org.wpilib.driverstation.Alliance;
import org.wpilib.math.geometry.*;

/** Publishes robot components, predicted arcs, and active projectiles for AdvantageScope. */
public final class RobotStateVisualizer {
  private final SwerveSubsystem drive;
  private final Superstructure superstructure;
  private final GamePiecePosePublisher gamePiecePublisher = new GamePiecePosePublisher();

  public RobotStateVisualizer(SwerveSubsystem drive, Superstructure superstructure) {
    this.drive = drive;
    this.superstructure = superstructure;
  }

  public void periodic() {
    Pose2d robotPose = drive != null ? drive.getPose() : null;
    if (!isValidPose(robotPose)) {
      clearPredictionOutputs();
      Logger.recordOutput("FieldSimulation/ActiveProjectiles", new Pose3d[] {});
      return;
    }

    boolean simTerrainEnabled = GlobalConstants.MODE == RobotMode.SIM;
    Pose3d robotPose3d =
        simTerrainEnabled
            ? Rebuilt2026FieldModel.terrainAdjustedRobotPose(robotPose)
            : new Pose3d(robotPose);

    Logger.recordOutput("FieldSimulation/RobotPosition", robotPose);
    Logger.recordOutput("FieldSimulation/RobotPose3d", robotPose3d);
    Logger.recordOutput(
        "FieldSimulation/FieldMarkers3d",
        simTerrainEnabled ? Rebuilt2026FieldModel.staticFieldMarkers() : new Pose3d[] {});
    Logger.recordOutput(
        "FieldSimulation/BumpHeightMeters",
        simTerrainEnabled
            ? Rebuilt2026FieldModel.bumpHeightMeters(robotPose.getTranslation())
            : 0.0);
    Logger.recordOutput(
        "FieldSimulation/BumpPitchRadians",
        simTerrainEnabled
            ? Rebuilt2026FieldModel.bumpPitchRadians(robotPose.getTranslation())
            : 0.0);
  }

  public void reset() {
    clearPredictionOutputs();
    gamePiecePublisher.publishActiveProjectiles(new Pose3d[] {});
  }

  private void clearPredictionOutputs() {
    gamePiecePublisher.publishPredictedArc(new Pose3d[] {});
    gamePiecePublisher.publishReleasePose(null);
    gamePiecePublisher.publishImpactPose(null);
    gamePiecePublisher.publishShotMarkers(null, null, null);
    Logger.recordOutput("FieldSimulation/TargetPose3d", new Pose3d[] {});
  }

  private static boolean isValidPose(Pose2d pose) {
    return pose != null
        && Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians());
  }

  private static Translation2d sanitize(Translation2d velocity) {
    if (velocity == null
        || !Double.isFinite(velocity.getX())
        || !Double.isFinite(velocity.getY())) {
      return new Translation2d();
    }
    return velocity;
  }

  private static Alliance inferAllianceFromPose(Pose2d pose) {
    return pose != null && pose.getX() <= GlobalConstants.FieldConstants.fieldLength * 0.5
        ? Alliance.BLUE
        : Alliance.RED;
  }
}
