package frc4488.lib.hardwareio;

import edu.wpi.first.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class GyroIOInputs {
  public Rotation2d yaw = Rotation2d.kZero;
  public Rotation2d pitch = Rotation2d.kZero;
  public Rotation2d roll = Rotation2d.kZero;
  public double yawVelocity;
  public double pitchVelocity;
  public double rollVelocity;
}
