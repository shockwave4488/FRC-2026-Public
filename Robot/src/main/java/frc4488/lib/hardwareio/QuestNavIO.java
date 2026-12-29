package frc4488.lib.hardwareio;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import frc4488.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;

public abstract class QuestNavIO implements GenericIO {
  protected final QuestNavIOInputsAutoLogged inputs;
  protected Transform2d ROBOT_TO_QUEST;

  public QuestNavIO(Transform2d transform) {
    inputs = new QuestNavIOInputsAutoLogged();
    ROBOT_TO_QUEST = transform;
  }

  @Override
  public void updateInputs() {
    Logger.processInputs("QuestNav", inputs);
  }

  public static QuestNavIO create(Transform2d transform) {
    if (Constants.IS_REPLAY) {
      return new QuestNavIOReplay(transform);
    } else {
      return new QuestNavIOReal(transform);
    }
  }

  public double getBatteryPercent() {
    return inputs.batteryPercent;
  }

  public double getTimestamp() {
    return inputs.timestamp;
  }

  public boolean getConnected() {
    return inputs.connected;
  }

  public boolean getTrackingStatus() {
    return inputs.trackingStatus;
  }

  public int getFrameCount() {
    return inputs.frameCount;
  }

  public int getTrackingLostCounter() {
    return inputs.trackingLostCounter;
  }

  public Pose2d getPose() {
    return inputs.poses[inputs.poses.length - 1];
  }

  public Pose2d[] getPoses() {
    return inputs.poses;
  }

  public double[] getPoseTimestamps() {
    return inputs.poseTimestamps;
  }

  public void setMountPose(Pose2d pose) {
    ROBOT_TO_QUEST = pose.minus(inputs.rawPoses[inputs.rawPoses.length - 1]);
  }

  public void setPose(Pose2d pose, Rotation2d angle) {}
}
