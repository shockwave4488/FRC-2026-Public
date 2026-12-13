package frc4488.robot.commands.drive;

import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.command2.Command;
import org.wpilib.command2.RunCommand;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.robot.subsystems.drive.DriveRelativeTo;
import frc4488.robot.subsystems.drive.SwerveDrive;

public class AutoAlign {

  public static Command autoAlignTranslation(
      Translation2d target, SwerveDrive swerve, AutoPIDControllerContainer pid) {
    return new RunCommand(
            () -> {
              Translation2d translationDiff = target.minus(swerve.getPose().getTranslation());
              double distance = translationDiff.getNorm();
              double frictionFeedForward =
                  distance >= 0.04 ? swerve.MAX_TRANSLATIONAL_VELOCITY * 0.02 : 0;
              Rotation2d angleToTarget = translationDiff.getAngle().get();
              double velocity =
                  Math.min(
                      Math.abs(pid.xPidController.calculate(distance, 0) + frictionFeedForward),
                      swerve.MAX_TRANSLATIONAL_VELOCITY);
              double xVel = velocity * angleToTarget.getCos();
              double yVel = velocity * angleToTarget.getSin();

              swerve.setTranslationalSpeeds(xVel, yVel);
            },
            swerve.translationRequirement)
        .beforeStarting(
            () -> {
              pid.xPidController.reset();
              swerve.setRelativeTo(DriveRelativeTo.GYRO);
            })
        .finallyDo(() -> swerve.setTranslationalSpeeds(0, 0));
  }

  public static Command autoAlignTranslationFinishing(
      Translation2d target,
      SwerveDrive swerve,
      AutoPIDControllerContainer pid,
      double translationTolerance,
      double translationVelocityTolerance) {
    return autoAlignTranslation(target, swerve, pid)
        .until(
            () ->
                target.minus(swerve.getPose().getTranslation()).getNorm() <= translationTolerance
                    && Math.hypot(
                            swerve.getSpeeds().vx,
                            swerve.getSpeeds().vy)
                        <= translationVelocityTolerance);
  }

  public static Command autoAlignRotation(
      Rotation2d rotation, SwerveDrive swerve, AutoPIDControllerContainer pid) {
    return new RunCommand(
            () -> swerve.setRotation(rotation.getRadians()), swerve.rotationRequirement)
        .beforeStarting(() -> swerve.setRelativeTo(DriveRelativeTo.GYRO))
        .finallyDo(() -> swerve.setRotation(null));
  }

  public static Command autoAlignRotationFinishing(
      Rotation2d rotation,
      SwerveDrive swerve,
      AutoPIDControllerContainer pid,
      double degreesTolerance,
      double degreesVelocityTolerance) {
    return autoAlignRotation(rotation, swerve, pid)
        .until(
            () ->
                Math.abs(swerve.getPose().getRotation().minus(rotation).getDegrees())
                        <= degreesTolerance
                    && Rotation2d.fromRadians(swerve.getSpeeds().omega).getDegrees()
                        <= degreesVelocityTolerance);
  }

  public static Command autoAlign(
      Pose2d target, SwerveDrive swerve, AutoPIDControllerContainer pid) {
    return autoAlignTranslation(target.getTranslation(), swerve, pid)
        .alongWith(autoAlignRotation(target.getRotation(), swerve, pid));
  }

  public static Command autoAlignFinishing(
      Pose2d target,
      SwerveDrive swerve,
      AutoPIDControllerContainer pid,
      double translationTolerance,
      double translationVelocityTolerance,
      double degreesTolerance,
      double degreesVelocityTolerance) {
    return autoAlign(target, swerve, pid)
        .until(
            () ->
                Math.abs(swerve.getPose().getRotation().minus(target.getRotation()).getDegrees())
                        <= degreesTolerance
                    && Rotation2d.fromRadians(swerve.getSpeeds().omega).getDegrees()
                        <= degreesVelocityTolerance
                    && target.getTranslation().minus(swerve.getPose().getTranslation()).getNorm()
                        <= translationTolerance
                    && Math.hypot(
                            swerve.getSpeeds().vx,
                            swerve.getSpeeds().vy)
                        <= translationVelocityTolerance);
  }
}
