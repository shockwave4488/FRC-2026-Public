package frc4488.robot.commands.other;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc4488.lib.sensors.vision.Limelight;
import frc4488.robot.subsystems.drive.QuestNavSubsystem;
import frc4488.robot.subsystems.drive.SwerveDrive;

public class InitPositionFromTag {

  public static Command create(SwerveDrive swerve, Limelight camera) {
    return new WaitUntilCommand(() -> camera.hasTargets())
        .andThen(() -> swerve.resetOdometry(camera.getRobotPose().value().toPose2d()));
  }

  public static Command createQuest(SwerveDrive swerve, Limelight camera, QuestNavSubsystem quest) {
    return new WaitUntilCommand(() -> camera.hasTargets())
        .andThen(
            () -> {
              swerve.resetOdometry(camera.getRobotPose().value().toPose2d());
              quest.setPose(camera.getRobotPose().value().toPose2d(), swerve.getGyroYaw());
            });
  }
}
