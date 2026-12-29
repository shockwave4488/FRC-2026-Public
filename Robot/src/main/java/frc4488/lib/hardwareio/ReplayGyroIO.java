package frc4488.lib.hardwareio;

import edu.wpi.first.math.geometry.Rotation2d;
import frc4488.lib.sensors.gyro.GyroIO;

public class ReplayGyroIO extends GyroIO {

  private Rotation2d yawOffset;
  private Rotation2d pitchOffset;
  private Rotation2d rollOffset;

  public ReplayGyroIO(String name) {
    super(name);
    yawOffset = Rotation2d.kZero;
    pitchOffset = Rotation2d.kZero;
    rollOffset = Rotation2d.kZero;
  }

  @Override
  public void reset() {}

  @Override
  public void setYawOffset(Rotation2d offset) {
    yawOffset = offset;
  }

  @Override
  public Rotation2d getYawOffset() {
    return yawOffset;
  }

  @Override
  public void setPitchOffset(Rotation2d offset) {
    pitchOffset = offset;
  }

  @Override
  public Rotation2d getPitchOffset() {
    return pitchOffset;
  }

  @Override
  public void setRollOffset(Rotation2d offset) {
    rollOffset = offset;
  }

  @Override
  public Rotation2d getRollOffset() {
    return rollOffset;
  }
}
