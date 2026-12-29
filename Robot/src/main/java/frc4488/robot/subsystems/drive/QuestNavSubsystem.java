package frc4488.robot.subsystems.drive;

import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc4488.lib.hardwareio.QuestNavIO;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;

public class QuestNavSubsystem extends ShockwaveSubsystemBase {

  private final QuestNavIO questNav;

  private final Matrix<N3, N1> QUESTNAV_STD_DEVS =
      VecBuilder.fill(
          0.02, // Trust down to n1 cm in X direction
          0.02, // Trust down to n2 cm in Y direction
          0.035 // Trust down to n3 degrees rotational
          );

  public QuestNavSubsystem(PreferencesParser prefs) {
    questNav =
        QuestNavIO.create(
            new Transform2d(
                new Translation2d(
                    prefs.tryGetValue(prefs::getDouble, "QuestXOffset", 0.0),
                    prefs.tryGetValue(prefs::getDouble, "QuestYOffset", 0.0)),
                Rotation2d.fromDegrees(
                    prefs.tryGetValue(prefs::getDouble, "QuestDegreesOffset", 0.0))));
    registerIO(questNav);
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void updateSmartDashboard() {}

  public void setPose(Pose2d pose, Rotation2d angle) {
    questNav.setPose(pose, angle);
  }

  public Command pushQuestDataCommand(SwerveDrive swerve) {
    return new InstantCommand(
            () -> {
              if (questNav.getPoses() != null && questNav.getPoses().length > 0) {
                for (int i = 0; i < questNav.getPoses().length; i++) {
                  swerve.consumeVisionEstimate(
                      questNav.getPoses()[i], questNav.getPoseTimestamps()[i], QUESTNAV_STD_DEVS);
                }
              }
            },
            this)
        .ignoringDisable(true);
  }
}
