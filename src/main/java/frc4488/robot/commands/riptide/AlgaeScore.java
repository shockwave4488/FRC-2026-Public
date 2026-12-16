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
import frc4488.robot.constants.Constants2025;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.riptide.Arm;
import frc4488.robot.subsystems.riptide.Manipulator;
import java.util.Set;
import java.util.function.Function;

public class AlgaeScore {

  private static final double PROCESSOR_TO_SWERVE_CENTER_DIST = 0.75;
  private static final double TRANSITION_POS_DIFF = 0.5;
  private static final double TRANSITION_ANGLE_DIFF = 0.2;
  private static final double MAX_POS_DIFF = 0.01;
  private static final double MAX_ANGLE_DIFF = 0.02;
  private static final double MAX_POS_VEL = 0.01;
  private static final double MAX_ANGLE_VEL = 0.01;
  private static final double MAX_SPEED = 1;

  private static Command scoreInProcessor(
      Function<Pose2d, Command> swerve,
      Set<Subsystem> swerveRequirements,
      Subsystem holdDriveRequirement,
      Arm arm,
      Manipulator manipulator) {
    Command score =
        LogCommand.sequence(
            arm.moveTo(Arm.Position.PROCESSOR).until(arm::isAtTarget),
            manipulator.outtakeAlgaeCommand());
    if (holdDriveRequirement != null) {
      score = LogCommand.parallel(score, Commands.idle(holdDriveRequirement).asProxy());
    }
    return LogCommand.sequence(
        Commands.defer(
            () ->
                swerve.apply(
                    Constants2025.FieldConstants.getInstance()
                        .aprilTags
                        .getTagPose(Constants2025.FieldConstants.getInstance().Processor)
                        .get()
                        .toPose2d()
                        .transformBy(
                            new Transform2d(PROCESSOR_TO_SWERVE_CENTER_DIST, 0, Rotation2d.kPi))),
            swerveRequirements),
        score);
  }

  public static Command guidedScoreInProcessor(
      SwerveDrive swerve, Arm arm, Manipulator manipulator, AutoPIDControllerContainer pids) {
    return scoreInProcessor(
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
            Set.of(swerve.rotationRequirement, swerve.modifierRequirement),
            swerve.driveRequirement,
            arm,
            manipulator)
        .withName("Guided Processor Score");
  }

  public static Command autoScoreInProcessor(
      SwerveDrive swerve, Arm arm, Manipulator manipulator, PathConstraints constraints) {
    return scoreInProcessor(
            target -> SmartDriveToPosition.create(swerve, constraints, target, true),
            Set.of(swerve.driveRequirement, swerve.rotationRequirement),
            null,
            arm,
            manipulator)
        .withName("Auto Processor Score");
  }
}
