package frc4488.robot.commands.riptide;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.lib.commands.LogCommand;
import frc4488.robot.commands.drive.PIDDrive;
import frc4488.robot.commands.drive.RotateToAngle;
import frc4488.robot.commands.drive.SwerveModifierCommand.GuideParams;
import frc4488.robot.commands.drive.SwerveModifierCommand.SwerveModifier;
import frc4488.robot.constants.Constants2025.FieldConstants.Source;
import frc4488.robot.constants.Constants2025.FieldConstants.SourceAlignment;
import frc4488.robot.constants.Constants2025.FieldConstants.SourcePosition;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.riptide.Arm;
import frc4488.robot.subsystems.riptide.Manipulator;
import java.util.Set;

public class CoralIntake {

  private static final double MAX_POS_DIFF = 0.01;
  private static final double MAX_ANGLE_DIFF = 0.02;
  private static final double MAX_POS_VEL = 0.01;
  private static final double MAX_ANGLE_VEL = 0.01;
  private static final double MAX_SPEED = 1;

  public static Command intakeWithArm(Arm arm, Manipulator manipulator) {
    return LogCommand.sequence(
        arm.moveTo(Arm.Position.HP_INTAKE, false).until(arm::isAtTarget),
        manipulator.intakeCoralCommand(Arm.Position.HP_INTAKE.isOnBack()));
  }

  public static Command intakeWithArmPersistent(Arm arm, Manipulator manipulator) {
    return LogCommand.repeat(
        LogCommand.either(
            LogCommand.parallel(
                    arm.moveTo(Arm.Position.HP_INTAKE, false), manipulator.stopCommand())
                .onlyWhile(manipulator::isCoralInIntake),
            intakeWithArm(arm, manipulator),
            manipulator::isCoralInIntake));
  }

  public static final double SOURCE_TO_SWERVE_CENTER_DIST = 0.5;

  public static Command guidedIntake(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      ProfiledPIDController thetaPID,
      Source source) {
    return LogCommand.parallel(
            new RotateToAngle(swerve, thetaPID, () -> source.getRotation()),
            Commands.runEnd(
                () ->
                    swerve.setModifier(
                        SwerveModifier.forGuideToLine(
                            source
                                .getPos(SourceAlignment.CENTER)
                                .plus(
                                    new Transform2d(
                                        -SOURCE_TO_SWERVE_CENTER_DIST, 0, Rotation2d.kZero)),
                            true,
                            swerve.getOdometry(),
                            GuideParams.SLOW)),
                swerve::clearModifier,
                swerve.modifierRequirement),
            intakeWithArmPersistent(arm, manipulator))
        .withName("Guided Coral Intake [" + source + "]");
  }

  public static Command guidedIntakeNearest(
      SwerveDrive swerve, Arm arm, Manipulator manipulator, ProfiledPIDController thetaPID) {
    return Commands.defer(
            () ->
                guidedIntake(
                    swerve,
                    arm,
                    manipulator,
                    thetaPID,
                    SourcePosition.getNearest(swerve.getOdometry().getTranslation()).getSource()),
            Set.of(swerve.rotationRequirement, swerve.modifierRequirement, arm, manipulator))
        .withName("Guided Coral Intake Nearest");
  }

  public static Command autoIntake(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      SourcePosition sourcePos,
      AutoPIDControllerContainer pid) {
    return LogCommand.deadline(
            manipulator.intakeCoralCommand(false),
            PIDDrive.createWithRotationFinishing(
                swerve,
                pid,
                MAX_SPEED,
                sourcePos
                    .getPos()
                    .plus(new Transform2d(-SOURCE_TO_SWERVE_CENTER_DIST, 0, Rotation2d.kZero)),
                MAX_POS_DIFF,
                MAX_ANGLE_DIFF,
                MAX_POS_VEL,
                MAX_ANGLE_VEL),
            arm.moveTo(Arm.Position.HP_INTAKE, false).until(arm::isAtTarget))
        .withName("Auto Coral Intake [" + sourcePos + "]");
  }

  public static Command autoIntakeNearest(
      SwerveDrive swerve, Arm arm, Manipulator manipulator, AutoPIDControllerContainer pid) {
    return Commands.defer(
            () ->
                autoIntake(
                    swerve,
                    arm,
                    manipulator,
                    SourcePosition.getNearest(swerve.getOdometry().getTranslation()),
                    pid),
            Set.of(swerve.driveRequirement, swerve.rotationRequirement, arm, manipulator))
        .withName("Auto Coral Intake");
  }
}
