package frc4488.robot.commands.riptide;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.Subsystem;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.lib.commands.LogCommand;
import frc4488.robot.commands.drive.PIDDrive;
import frc4488.robot.commands.drive.SwerveModifierCommand;
import frc4488.robot.commands.drive.SwerveModifierCommand.GuideParams;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefAlign;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefHeight;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefPillar;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefSide;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.riptide.Arm;
import frc4488.robot.subsystems.riptide.Arm.Position;
import frc4488.robot.subsystems.riptide.Manipulator;
import java.util.Set;
import java.util.function.BooleanSupplier;
import java.util.function.Function;

public class CoralScore {

  public static final double PILLAR_TO_SWERVE_CENTER_DIST_L1 = 0.77;
  public static final double PILLAR_TO_SWERVE_CENTER_DIST_L2 = 0.64;
  public static final double PILLAR_TO_SWERVE_CENTER_DIST_L3_L4 = 0.55;
  private static final double TRANSITION_POS_DIFF = 0.5;
  private static final double TRANSITION_ANGLE_DIFF = 0.2;
  private static final double MAX_POS_DIFF = 0.015;
  private static final double MAX_ANGLE_DIFF = 0.01;
  private static final double MAX_POS_VEL = 0.02;
  private static final double MAX_ANGLE_VEL = 0.01;
  private static final double MAX_SPEED = 1;
  private static final double ALIGN_TIMEOUT = 2;

  private static Command score(
      Function<Pose2d, Command> swerve,
      Subsystem holdDriveRequirement,
      Arm arm,
      Manipulator manipulator,
      Pose2d pillarPos,
      Arm.Position armPos) {
    Pose2d targetPos =
        pillarPos.plus(
            new Transform2d(
                armPos == Arm.Position.CORAL_L1
                    ? -PILLAR_TO_SWERVE_CENTER_DIST_L1
                    : (armPos == Arm.Position.CORAL_L2
                        ? -PILLAR_TO_SWERVE_CENTER_DIST_L2
                        : -PILLAR_TO_SWERVE_CENTER_DIST_L3_L4),
                0,
                Rotation2d.kZero));
    if (armPos.isOnBack()) {
      targetPos = targetPos.transformBy(new Transform2d(0, 0, Rotation2d.kPi));
    }
    Command score =
        LogCommand.sequence(
            arm.moveTo(armPos).until(arm::isAtTarget),
            manipulator.outtakeCoralCommand(armPos.isOnBack(), armPos == Position.CORAL_L1));
    if (holdDriveRequirement != null) {
      score = LogCommand.parallel(score, Commands.idle(holdDriveRequirement).asProxy());
    }
    Command swerveCommand =
        Commands.either(
            swerve.apply(targetPos).withTimeout(3),
            swerve.apply(targetPos),
            RobotState::isAutonomous);
    return LogCommand.sequence(swerveCommand, score);
  }

  private static Command guidedScore(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      BooleanSupplier bypassSwerve,
      Pose2d pillarPos,
      Arm.Position armPos) {
    return score(
        targetPos ->
            SwerveModifierCommand.guidedDriveToPositionWithPID(
                    swerve,
                    targetPos,
                    pids,
                    MAX_SPEED,
                    GuideParams.DEFAULT,
                    TRANSITION_POS_DIFF,
                    TRANSITION_ANGLE_DIFF,
                    MAX_POS_DIFF,
                    MAX_ANGLE_DIFF,
                    MAX_POS_VEL,
                    MAX_ANGLE_VEL)
                .until(bypassSwerve),
        swerve.driveRequirement,
        arm,
        manipulator,
        pillarPos,
        armPos);
  }

  public static Command guidedScore(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      BooleanSupplier bypassSwerve,
      ReefPillar pillar,
      ReefHeight level) {
    return guidedScore(
            swerve,
            arm,
            manipulator,
            pids,
            bypassSwerve,
            pillar.getPos(),
            Arm.Position.fromReefCoral(level))
        .withName("Guided Coral Score [" + pillar + " - " + level + "]");
  }

  public static Command guidedScoreNearest(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      BooleanSupplier bypassSwerve,
      ReefAlign align,
      ReefHeight level) {
    return Commands.defer(
            () ->
                guidedScore(
                    swerve,
                    arm,
                    manipulator,
                    pids,
                    bypassSwerve,
                    ReefPillar.of(
                        ReefSide.getNearest(swerve.getOdometry().getTranslation()), align),
                    level),
            Set.of(swerve.rotationRequirement, swerve.modifierRequirement, arm, manipulator))
        .withName("Guided Coral Score Nearest");
  }

  public static Command guidedScoreCenterL1(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      BooleanSupplier bypassSwerve,
      ReefSide side) {
    return guidedScore(
            swerve,
            arm,
            manipulator,
            pids,
            bypassSwerve,
            side.getCenterPos(),
            Arm.Position.CORAL_L1)
        .withName("Guided Coral Score Center L1 [" + side + "]");
  }

  public static Command guidedScoreCenterL1Nearest(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      BooleanSupplier bypassSwerve) {
    return Commands.defer(
            () ->
                guidedScoreCenterL1(
                    swerve,
                    arm,
                    manipulator,
                    pids,
                    bypassSwerve,
                    ReefSide.getNearest(swerve.getOdometry().getTranslation())),
            Set.of(swerve.rotationRequirement, swerve.modifierRequirement, arm, manipulator))
        .withName("Guided Coral Score Center L1 Nearest");
  }

  private static Command autoScore(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      Pose2d pillarPos,
      Arm.Position armPos) {
    return score(
        targetPos ->
            PIDDrive.createWithRotationFinishing(
                swerve,
                pids,
                MAX_SPEED,
                targetPos,
                MAX_POS_DIFF,
                MAX_ANGLE_DIFF,
                MAX_POS_VEL,
                MAX_ANGLE_VEL,
                ALIGN_TIMEOUT),
        null,
        arm,
        manipulator,
        pillarPos,
        armPos);
  }

  public static Command autoScore(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      ReefPillar pillar,
      ReefHeight level) {
    return autoScore(
            swerve, arm, manipulator, pids, pillar.getPos(), Arm.Position.fromReefCoral(level))
        .withName("Auto Coral Score [" + pillar + " - " + level + "]");
  }

  public static Command autoScoreNearest(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      ReefAlign align,
      ReefHeight level) {
    return Commands.defer(
            () ->
                autoScore(
                    swerve,
                    arm,
                    manipulator,
                    pids,
                    ReefPillar.of(
                        ReefSide.getNearest(swerve.getOdometry().getTranslation()), align),
                    level),
            Set.of(swerve.driveRequirement, swerve.rotationRequirement, arm, manipulator))
        .withName("Auto Coral Score Nearest");
  }

  public static Command autoScoreCenterL1(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      ReefSide side) {
    return autoScore(swerve, arm, manipulator, pids, side.getCenterPos(), Arm.Position.CORAL_L1)
        .withName("Auto Coral Score Center L1 [" + side + "]");
  }

  public static Command autoScoreCenterL1Nearest(
      SwerveDrive swerve, Arm arm, Manipulator manipulator, AutoPIDControllerContainer pids) {
    return Commands.defer(
            () ->
                autoScoreCenterL1(
                    swerve,
                    arm,
                    manipulator,
                    pids,
                    ReefSide.getNearest(swerve.getOdometry().getTranslation())),
            Set.of(swerve.driveRequirement, swerve.rotationRequirement, arm, manipulator))
        .withName("Auto Coral Score Center L1 Nearest");
  }
}
