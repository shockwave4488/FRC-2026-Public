package frc4488.robot.commands.supercell.drive;

import static frc4488.robot.commands.supercell.drive.BalanceOnChargeStation.driveAtHorizontalSpeed;
import static frc4488.robot.commands.supercell.drive.BalanceOnChargeStation.getDriveDirection;
import static frc4488.robot.commands.supercell.drive.BalanceOnChargeStation.getTilt;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import frc4488.lib.commands.CommandUtil;
import frc4488.lib.commands.LogCommand;
import frc4488.lib.controlsystems.SupplierCache;
import frc4488.robot.commands.drive.RotateToAngle;
import frc4488.robot.constants.Constants2023.FieldConstants;
import frc4488.robot.subsystems.drive.SwerveDrive;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.Predicate;
import java.util.function.Supplier;

public class DriveAndBalanceOnChargeStation {
  private DriveAndBalanceOnChargeStation() {}

  public static class ApproachBehavior {
    public static ApproachBehavior fromVelocity(
        SwerveDrive swerve, Supplier<Double> approachSpeed) {
      SupplierCache<Double> metersPerSecond = new SupplierCache<>(approachSpeed);
      return new ApproachBehavior(
              driveAtHorizontalSpeed(swerve, metersPerSecond::current),
              swerve2 -> hasClimbingStarted(swerve, metersPerSecond.current()))
          .withSetup(metersPerSecond::update);
    }

    public static ApproachBehavior fromSpeedWithPoseDirection(
        SwerveDrive swerve, double approachSpeed) {
      return fromVelocity(
          swerve,
          () ->
              Math.copySign(
                  approachSpeed,
                  FieldConstants.CHARGE_STATION_CENTER_X - swerve.getOdometry().getX()));
    }

    public ApproachBehavior withDelayTime(
        SwerveDrive swerve, double approachSpeed, double durationSeconds) {
      AtomicInteger direction = new AtomicInteger();
      return afterClimbingDo(
          LogCommand.sequence(
              Commands.runOnce(() -> direction.set(getDriveDirection(swerve))),
              LogCommand.endAfter(
                  driveAtHorizontalSpeed(swerve, () -> direction.get() * approachSpeed),
                  durationSeconds)));
    }

    public ApproachBehavior withTimeout(double timeoutSeconds) {
      return terminateEarlyAfter(new WaitCommand(timeoutSeconds));
    }

    public ApproachBehavior withRotation(
        SwerveDrive swerve, ProfiledPIDController thetaController, Rotation2d rotation) {
      return runWhileApproaching(new RotateToAngle(swerve, thetaController, () -> rotation));
    }

    public Predicate<SwerveDrive> eitherSide() {
      return swerve ->
          Math.abs(getTilt(swerve).getRadians()) > CLIMBING_CHARGE_STATION_ANGLE.getRadians();
    }

    public final Command approachCommand;
    public final Predicate<SwerveDrive> shouldStartClimbing;
    public Runnable setup = () -> {};
    public Command afterClimbing = Commands.none();
    public Command terminateEarlyCommand = CommandUtil.indefiniteInstantCommand(() -> {});
    public Command approachParallelCommand = Commands.none();

    public ApproachBehavior(Command approachCommand, Predicate<SwerveDrive> shouldStartClimbing) {
      this.approachCommand = approachCommand;
      this.shouldStartClimbing = shouldStartClimbing;
    }

    public ApproachBehavior withSetup(Runnable setup) {
      this.setup = setup;
      return this;
    }

    public ApproachBehavior afterClimbingDo(Command command) {
      afterClimbing = command;
      return this;
    }

    public ApproachBehavior terminateEarlyAfter(Command command) {
      terminateEarlyCommand = command;
      return this;
    }

    public ApproachBehavior runWhileApproaching(Command command) {
      approachParallelCommand = command;
      return this;
    }
  }

  private static final Rotation2d CLIMBING_CHARGE_STATION_ANGLE = Rotation2d.fromDegrees(10);

  private static boolean hasClimbingStarted(SwerveDrive swerve, int chargeStationDirection) {
    return getTilt(swerve)
                .minus(CLIMBING_CHARGE_STATION_ANGLE.times(-chargeStationDirection))
                .getRadians()
            * chargeStationDirection
        < 0;
  }

  private static boolean hasClimbingStarted(SwerveDrive swerve, double approachVelocity) {
    return hasClimbingStarted(swerve, (int) Math.signum(approachVelocity));
  }

  public static Command create(SwerveDrive swerve, ApproachBehavior behavior) {
    AtomicBoolean terminateEarly = new AtomicBoolean();
    return LogCommand.sequence(
        CommandUtil.withName(
            Commands.runOnce(
                () -> {
                  terminateEarly.set(false);
                  behavior.setup.run();
                }),
            "Setup"),
        LogCommand.endWhen(
            LogCommand.sequence(
                LogCommand.deadline(
                    LogCommand.sequence(
                        LogCommand.race(
                            LogCommand.endWhen(
                                CommandUtil.withName(behavior.approachCommand, "ApproachStation"),
                                () -> behavior.shouldStartClimbing.test(swerve)),
                            LogCommand.sequence(
                                behavior.terminateEarlyCommand,
                                Commands.runOnce(() -> terminateEarly.set(true)))),
                        behavior.afterClimbing),
                    behavior.approachParallelCommand),
                CommandUtil.withName(BalanceOnChargeStation.create(swerve), "Balance")),
            terminateEarly::get));
  }
}
