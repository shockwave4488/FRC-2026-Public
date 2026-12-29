package frc4488.robot.commands.drive;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.lib.commands.DoneCycleCommand;
import frc4488.lib.controlsystems.DoneCycleMachine;
import frc4488.robot.subsystems.drive.DriveRelativeTo;
import frc4488.robot.subsystems.drive.SwerveDrive;

public class PIDDrive {

  public static Command create(
      SwerveDrive swerve, AutoPIDControllerContainer pids, double maxSpeed, Translation2d target) {
    return Commands.runEnd(
        () -> {
          double x = pids.xPidController.calculate(swerve.getOdometry().getX(), target.getX());
          double y = pids.yPidController.calculate(swerve.getOdometry().getY(), target.getY());
          double velocity = Math.sqrt(x * x + y * y);
          if (velocity > maxSpeed) {
            x *= maxSpeed / velocity;
            y *= maxSpeed / velocity;
          }
          swerve.setTranslationSpeeds(x, y, DriveRelativeTo.FIELD);
        },
        () -> swerve.setTranslationSpeeds(0, 0, DriveRelativeTo.ROBOT),
        swerve.driveRequirement);
  }

  public static Command createWithRotation(
      SwerveDrive swerve, AutoPIDControllerContainer pids, double maxSpeed, Pose2d target) {
    return create(swerve, pids, maxSpeed, target.getTranslation())
        .alongWith(new RotateToAngle(swerve, pids.thetaPidController, target::getRotation));
  }

  public static Command createFinishing(
      SwerveDrive swerve,
      AutoPIDControllerContainer pids,
      double maxSpeed,
      Translation2d target,
      double maxPosDiff,
      double maxPosVel,
      double timeout) {
    return new DoneCycleCommand<>(create(swerve, pids, maxSpeed, target), true)
        .withDoneCycles(
            DoneCycleMachine.supplierWithMinCycles(
                () -> swerve.isNear(Translation2d.kZero, Double.MAX_VALUE, maxPosVel),
                (int) (timeout / 0.02)))
        .until(() -> swerve.isNear(target, maxPosDiff, maxPosVel));
  }

  public static Command createFinishing(
      SwerveDrive swerve,
      AutoPIDControllerContainer pids,
      double maxSpeed,
      Translation2d target,
      double maxPosDiff,
      double maxPosVel) {
    return createFinishing(swerve, pids, maxSpeed, target, maxPosDiff, maxPosVel, Double.MAX_VALUE);
  }

  public static Command createWithRotationFinishing(
      SwerveDrive swerve,
      AutoPIDControllerContainer pids,
      double maxSpeed,
      Pose2d target,
      double maxPosDiff,
      double maxAngleDiff,
      double maxPosVel,
      double maxAngleVel,
      double timeout) {
    return new DoneCycleCommand<>(createWithRotation(swerve, pids, maxSpeed, target), true)
        .withDoneCycles(
            DoneCycleMachine.supplierWithMinCycles(
                () ->
                    swerve.isNear(
                        Pose2d.kZero, Double.MAX_VALUE, Double.MAX_VALUE, maxPosVel, maxAngleVel),
                (int) (timeout / 0.02)))
        .until(() -> swerve.isNear(target, maxPosDiff, maxAngleDiff, maxPosVel, maxAngleVel));
  }

  public static Command createWithRotationFinishing(
      SwerveDrive swerve,
      AutoPIDControllerContainer pids,
      double maxSpeed,
      Pose2d target,
      double maxPosDiff,
      double maxAngleDiff,
      double maxPosVel,
      double maxAngleVel) {
    return createWithRotationFinishing(
        swerve,
        pids,
        maxSpeed,
        target,
        maxPosDiff,
        maxAngleDiff,
        maxPosVel,
        maxAngleVel,
        Double.MAX_VALUE);
  }
}
