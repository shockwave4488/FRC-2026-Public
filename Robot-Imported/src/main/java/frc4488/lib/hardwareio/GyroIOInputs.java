package frc4488.lib.hardwareio;

import org.wpilib.math.geometry.Rotation2d;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class GyroIOInputs {
  public Rotation2d yaw = Rotation2d.ZERO;
  public Rotation2d pitch = Rotation2d.ZERO;
  public Rotation2d roll = Rotation2d.ZERO;
  public double yawVelocity;
  public double pitchVelocity;
  public double rollVelocity;
}
