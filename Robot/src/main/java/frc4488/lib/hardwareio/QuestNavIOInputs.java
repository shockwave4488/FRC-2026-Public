package frc4488.lib.hardwareio;

import edu.wpi.first.math.geometry.Pose2d;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class QuestNavIOInputs {
  public double batteryPercent;
  public double timestamp;
  public boolean trackingStatus;
  public boolean connected;
  public int frameCount;
  public int trackingLostCounter;
  public Pose2d[] poses;
  public Pose2d[] rawPoses;
  public double[] poseTimestamps;
}
