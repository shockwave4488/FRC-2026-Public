package frc4488.robot.commands.erosion;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc4488.lib.misc.Util;
import frc4488.robot.commands.drive.RotateTowardsPosition;
import frc4488.robot.commands.drive.SwerveModifierCommand;
import frc4488.robot.commands.drive.SwerveModifierCommand.SwerveModifier;
import frc4488.robot.constants.Constants2026.FieldConstants;
import frc4488.robot.subsystems.drive.DriveRelativeTo;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.erosion.Indexer;
import frc4488.robot.subsystems.erosion.Indexer.IndexerMotorState;
import frc4488.robot.subsystems.erosion.Shooter;
import org.littletonrobotics.junction.Logger;

public class ShootOnTheMove extends Command {
  private final InterpolatingDoubleTreeMap hubDistanceToTimeOfFlight =
      new InterpolatingDoubleTreeMap();
  private static final double TIME_COMPENSATION_FACTOR = 0.0;
  private static final int TOF_CONVERGENCE_COUNT = 5;
  private static final double THETA_EPSILON = 10;
  private static final double INITIAL_RPM_EPSILON = 60;
  private static final double SHOOTING_RPM_EPSILON = 200;
  private static final double ROTATION_P = 30;
  private static final double ROTATION_D = 0.1;
  private static final double TOF_MULTIPLIER = 1.2; // until we can better tune the table
  private final RotateTowardsPosition rotateCommand;
  private Translation2d target = FieldConstants.Hub.CENTER.getPos();
  private boolean staticShot = false;
  private double staticRPM;
  private double staticHood;

  private final SwerveDrive swerve;
  private final Shooter shooter;
  private final Indexer indexer;

  private ShootOnTheMove(SwerveDrive swerve, Shooter shooter, Indexer indexer) {
    this.swerve = swerve;
    this.shooter = shooter;
    this.indexer = indexer;
    rotateCommand =
        new RotateTowardsPosition(
            swerve,
            new ProfiledPIDController(
                ROTATION_P, 0, ROTATION_D, new Constraints(Double.MAX_VALUE, Double.MAX_VALUE)),
            () -> target);
    rotateCommand.keepUpdating(true);
    setInterpolationPoints();
    addRequirements(shooter, indexer);
  }

  public ShootOnTheMove(
      SwerveDrive swerve, Shooter shooter, Indexer indexer, double rpm, double hood) {
    this(swerve, shooter, indexer);
    staticShot = true;
    staticRPM = rpm;
    staticHood = hood;
  }

  public static Command create(SwerveDrive swerve, Shooter shooter, Indexer indexer) {
    ShootOnTheMove command = new ShootOnTheMove(swerve, shooter, indexer);
    return new ParallelCommandGroup(
            command,
            command.getRotateCommand(),
            new SwerveModifierCommand(swerve)
                .bindModifier(new Trigger(() -> true), SwerveModifier.forSpeed(0.3)))
        .withName("ShootOnTheMove");
  }

  private Command getRotateCommand() {
    return rotateCommand;
  }

  @Override
  public void execute() {
    double hubDistance =
        swerve.getOdometry().getTranslation().getDistance(FieldConstants.Hub.CENTER.getPos());
    ChassisSpeeds compensatedChassisSpeeds =
        swerve
            .getRelativeChassisSpeeds(DriveRelativeTo.FIELD)
            .plus(swerve.getFieldRelativeChassisAcceleration().times(TIME_COMPENSATION_FACTOR));
    double tof = hubDistanceToTimeOfFlight.get(hubDistance) * TOF_MULTIPLIER;
    Translation2d virtualTarget = null;
    for (int i = 0; i < TOF_CONVERGENCE_COUNT; i++) {
      virtualTarget =
          FieldConstants.Hub.CENTER
              .getPos()
              .minus(
                  new Translation2d(
                      compensatedChassisSpeeds.vxMetersPerSecond * tof,
                      compensatedChassisSpeeds.vyMetersPerSecond * tof));
      double newDist = swerve.getOdometry().getTranslation().getDistance(virtualTarget);
      double newTof = hubDistanceToTimeOfFlight.get(newDist) * TOF_MULTIPLIER;

      if (Math.abs(newTof - tof) <= 0.01) {
        break;
      } else {
        tof = newTof;
      }
    }
    target = virtualTarget;
    double distance = swerve.getOdometry().getTranslation().getDistance(target);
    double targetRPM = shooter.getRPMFromHubDistance(distance);
    Logger.recordOutput(
        "robotHubDistance",
        swerve.getOdometry().getTranslation().getDistance(FieldConstants.Hub.CENTER.getPos()));
    Logger.recordOutput("currentAngle", swerve.getOdometry().getRotation().getDegrees());
    Logger.recordOutput("virtualTarget", target);
    Logger.recordOutput("compensatedXVel", compensatedChassisSpeeds.vxMetersPerSecond);
    Logger.recordOutput("compensatedYVel", compensatedChassisSpeeds.vyMetersPerSecond);
    Logger.recordOutput("hoodReady", shooter.hoodReady());
    Logger.recordOutput("targetRPM", targetRPM / 60);

    boolean rotateReady = true;
    if (rotateCommand.getTargetAngle() != null) {
      rotateReady =
          Util.isInRangeWithEpsilon(
              swerve.getOdometry().getRotation().getDegrees(),
              rotateCommand.getTargetAngle().getDegrees(),
              THETA_EPSILON);
      Logger.recordOutput(
          "thetaError",
          rotateCommand.getTargetAngle().getDegrees()
              - swerve.getOdometry().getRotation().getDegrees());
      Logger.recordOutput("desiredAngle", rotateCommand.getTargetAngle().getDegrees());
    }
    Rotation2d hoodTarget = Rotation2d.fromDegrees(shooter.getHoodDegreesFromHubDistance(distance));

    if (staticShot) {
      rotateReady = true;
      targetRPM = staticRPM;
      hoodTarget = Rotation2d.fromDegrees(staticHood);
    }

    shooter.setHoodPosition(hoodTarget);
    shooter.setRPM(targetRPM);
    if (shooter.hoodReady()
        && rotateReady
        && Util.isInRangeWithEpsilon(shooter.getRPM(), targetRPM, INITIAL_RPM_EPSILON)) {
      indexer.setFeederRPM(targetRPM);
      indexer.setIndexerMotorState(IndexerMotorState.ForwardFull);
    } else if (shooter.hoodReady()
        && rotateReady
        && Util.isInRangeWithEpsilon(shooter.getRPM(), targetRPM, SHOOTING_RPM_EPSILON)) {
    } else {
      indexer.setFeederRPM(0);
    }
  }

  private void setInterpolationPoints() {
    hubDistanceToTimeOfFlight.put(1.1938, 0.9217);
    hubDistanceToTimeOfFlight.put(1.8034, 0.9904);
    hubDistanceToTimeOfFlight.put(2.413, 1.0813);
    hubDistanceToTimeOfFlight.put(3.0226, 1.1692);
    hubDistanceToTimeOfFlight.put(3.3274, 1.1871);
    hubDistanceToTimeOfFlight.put(3.6322, 1.2254);
    hubDistanceToTimeOfFlight.put(4.2418, 1.2912);
    hubDistanceToTimeOfFlight.put(4.8514, 1.2527);
  }
}
