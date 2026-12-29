package frc4488.robot.commands.riptide;

import com.pathplanner.lib.path.PathConstraints;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.lib.commands.LogCommand;
import frc4488.robot.commands.drive.SmartDriveToPosition;
import frc4488.robot.commands.drive.SwerveModifierCommand;
import frc4488.robot.commands.drive.SwerveModifierCommand.GuideParams;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefSide;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.riptide.Arm;
import frc4488.robot.subsystems.riptide.Manipulator;
import java.util.Set;
import java.util.function.Function;

public class AlgaeIntake {

  private static final double REEF_TO_SWERVE_CENTER_DIST = 0.5;
  private static final double TRANSITION_POS_DIFF = 0.5;
  private static final double TRANSITION_ANGLE_DIFF = 0.2;
  private static final double MAX_POS_DIFF = 0.01;
  private static final double MAX_ANGLE_DIFF = 0.02;
  private static final double MAX_POS_VEL = 0.01;
  private static final double MAX_ANGLE_VEL = 0.01;
  private static final double MAX_SPEED = 1;

  public static Command floorIntake(Arm arm, Manipulator manipulator) {
    return LogCommand.parallel(arm.moveTo(Arm.Position.FLOOR), manipulator.intakeAlgaeCommand())
        .withName("Algae Floor Intake");
  }

  private static Command reefIntake(
      Function<Pose2d, Command> swerve,
      Subsystem holdDriveRequirement,
      Arm arm,
      Manipulator manipulator,
      ReefSide side) {
    Arm.Position armPos = Arm.Position.fromReefAlgae(side);
    Command score =
        LogCommand.sequence(
            arm.moveTo(armPos).until(arm::isAtTarget), manipulator.intakeAlgaeCommand());
    if (holdDriveRequirement != null) {
      score = LogCommand.parallel(score, Commands.idle(holdDriveRequirement).asProxy());
    }
    return LogCommand.sequence(
        swerve.apply(
            side.getCenterPos()
                .plus(
                    new Transform2d(
                        -REEF_TO_SWERVE_CENTER_DIST,
                        0,
                        armPos.isOnBack() ? Rotation2d.kPi : Rotation2d.kZero))),
        score);
  }

  public static Command guidedReefIntake(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      ReefSide side) {
    return reefIntake(
            target ->
                SwerveModifierCommand.guidedDriveToPositionWithPID(
                    swerve,
                    target,
                    pids,
                    MAX_SPEED,
                    GuideParams.DEFAULT,
                    TRANSITION_POS_DIFF,
                    TRANSITION_ANGLE_DIFF,
                    MAX_POS_DIFF,
                    MAX_ANGLE_DIFF,
                    MAX_POS_VEL,
                    MAX_ANGLE_VEL),
            swerve.driveRequirement,
            arm,
            manipulator,
            side)
        .withName("Guided Reef Intake [" + side + "]");
  }

  public static Command guidedReefIntakeNearest(
      SwerveDrive swerve, Arm arm, Manipulator manipulator, AutoPIDControllerContainer pids) {
    return Commands.defer(
            () ->
                guidedReefIntake(
                    swerve,
                    arm,
                    manipulator,
                    pids,
                    ReefSide.getNearest(swerve.getOdometry().getTranslation())),
            Set.of(swerve.rotationRequirement, swerve.modifierRequirement, arm, manipulator))
        .withName("Guided Reef Intake Nearest");
  }

  public static Command autoReefIntake(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      PathConstraints constraints,
      ReefSide side) {
    return reefIntake(
            target -> SmartDriveToPosition.create(swerve, constraints, target, true),
            null,
            arm,
            manipulator,
            side)
        .withName("Auto Reef Intake [" + side + "]");
  }

  public static Command autoReefIntakeNearest(
      SwerveDrive swerve, Arm arm, Manipulator manipulator, PathConstraints constraints) {
    return Commands.defer(
            () ->
                autoReefIntake(
                    swerve,
                    arm,
                    manipulator,
                    constraints,
                    ReefSide.getNearest(swerve.getOdometry().getTranslation())),
            Set.of(swerve.driveRequirement, swerve.rotationRequirement, arm, manipulator))
        .withName("Auto Reef Intake Nearest");
  }
}
