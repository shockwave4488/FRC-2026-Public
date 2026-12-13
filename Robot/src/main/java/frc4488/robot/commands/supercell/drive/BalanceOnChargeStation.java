package frc4488.robot.commands.supercell.drive;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc4488.lib.commands.LogCommand;
import frc4488.robot.commands.drive.LockedSwerveDrive;
import frc4488.robot.commands.drive.LockedSwerveDrive.LockedMode;
import frc4488.robot.constants.Constants2023.RobotConstants.AutonomousConstants;
import frc4488.robot.subsystems.drive.DriveRelativeTo;
import frc4488.robot.subsystems.drive.SwerveDrive;
import java.util.function.DoubleSupplier;

public class BalanceOnChargeStation {
  /**
   * Gets the tilt of the robot on an inclined plane by combining pitch and roll information.
   * Negative when slanted upwards, regardless of yaw.
   *
   * @param zeroRollAngle Yaw at which driving up the inclined plane will result in no roll.
   */
  public static Rotation2d getTilt(SwerveDrive swerve, Rotation2d zeroRollAngle) {
    Rotation2d angleOffset =
        swerve.getOdometry().getRotation().plus(swerve.getGyroAdjustment()).minus(zeroRollAngle);
    return swerve
        .getGyroPitch()
        .times(angleOffset.getCos())
        .plus(swerve.getGyroRoll().times(angleOffset.getSin()));
  }

  public static Rotation2d getTilt(SwerveDrive swerve) {
    return getTilt(swerve, new Rotation2d()); // Charge station is parallel with the y-axis
  }

  private static boolean isBalanced(SwerveDrive swerve) {
    return Math.abs(getTilt(swerve).getRadians()) < BALANCED_RANGE.getRadians();
  }

  public static Command driveAtHorizontalSpeed(SwerveDrive swerve, DoubleSupplier metersPerSecond) {
    return Commands.run(
        () -> swerve.setTranslationSpeeds(metersPerSecond.getAsDouble(), 0, DriveRelativeTo.FIELD),
        swerve.driveRequirement);
  }

  public static int getDriveDirection(SwerveDrive swerve) {
    // By not passing in 180 degrees even if on the other side of the charge station, we can use
    // the tilt (negative next to the driver station, positive on the other side) to decide
    // which way to drive.
    return (int) -Math.signum(getTilt(swerve).getDegrees());
  }

  private static final Rotation2d BALANCED_RANGE = Rotation2d.fromDegrees(2.5);

  public static Command create(SwerveDrive swerve) {
    return LogCommand.repeat(
        LogCommand.sequence(
            LogCommand.endWhen(getTiltPIDCommand(swerve), () -> isBalanced(swerve)),
            LogCommand.endWhen(
                new LockedSwerveDrive(swerve, LockedMode.XShape), () -> !isBalanced(swerve))));
  }

  private static Command getTiltPIDCommand(SwerveDrive swerve) {
    @SuppressWarnings("resource")
    PIDController pid =
        new PIDController(
            AutonomousConstants.AUTO_BALANCE_P,
            AutonomousConstants.AUTO_BALANCE_I,
            AutonomousConstants.AUTO_BALANCE_D);

    return Commands.run(
        () ->
            swerve.setTranslationSpeeds(
                pid.calculate(getTilt(swerve).getDegrees(), 0), 0, DriveRelativeTo.FIELD),
        swerve.driveRequirement);
  }
}
