package frc4488.lib.hardwareio;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Transform3d;
import gg.questnav.questnav.PoseFrame;
import gg.questnav.questnav.QuestNav;
import java.util.Arrays;
import org.littletonrobotics.junction.Logger;

public class QuestNavIOReal extends QuestNavIO {
  private final QuestNav questnav;

  public QuestNavIOReal(Transform2d transform) {
    super(transform);
    questnav = new QuestNav();
    questnav.setPose(new Pose3d(new Pose2d().transformBy(transform)));
    updateInputs();
  }

  @Override
  public void updateInputs() {
    questnav.commandPeriodic();
    inputs.batteryPercent = questnav.getBatteryPercent().getAsInt();
    inputs.timestamp = questnav.getAppTimestamp().getAsDouble();
    inputs.connected = questnav.isConnected();
    inputs.trackingStatus = questnav.isTracking();
    inputs.frameCount = questnav.getFrameCount().getAsInt();
    inputs.trackingLostCounter = questnav.getTrackingLostCounter().getAsInt();
    PoseFrame[] poseFrames = questnav.getAllUnreadPoseFrames();
    if (poseFrames.length > 0) {
      PoseFrame[] poseFramesFiltered =
          Arrays.stream(poseFrames).filter(PoseFrame::isTracking).toArray(PoseFrame[]::new);
      if (poseFramesFiltered.length > 0) {
        inputs.rawPoses =
            Arrays.stream(poseFramesFiltered)
                .map(PoseFrame::questPose3d)
                .map(Pose3d::toPose2d)
                .toArray(Pose2d[]::new);
        inputs.poses =
            Arrays.stream(inputs.rawPoses)
                .map(Pose2d -> Pose2d.transformBy(ROBOT_TO_QUEST.inverse()))
                .toArray(Pose2d[]::new);
        inputs.poseTimestamps =
            Arrays.stream(poseFramesFiltered).mapToDouble(PoseFrame::dataTimestamp).toArray();
      }
    }

    Logger.processInputs("QuestNav", inputs);
  }

  @Override
  public void setPose(Pose2d pose, Rotation2d angle) {
    questnav.setPose(
        new Pose3d(pose.getX(), pose.getY(), 0, new Rotation3d(angle))
            .transformBy(new Transform3d(ROBOT_TO_QUEST)));
  }
}
