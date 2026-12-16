package frc4488.lib.hardwareio;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import frc4488.lib.sensors.gyro.GyroIO;

public class SimGyroIO extends GyroIO {
  private SwerveDriveKinematics kinematics;
  private SwerveModulePosition[] prevModulePositions;
  private SwerveModulePosition[] nextModulePositions;

  private Rotation2d yaw;
  private Rotation2d pitch;
  private Rotation2d roll;
  private Rotation2d yawOffset;
  private Rotation2d pitchOffset;
  private Rotation2d rollOffset;

  private boolean resetRequested;

  public SimGyroIO(
      String name, SwerveDriveKinematics kinematics, SwerveModulePosition[] modulePositions) {
    super(name);

    this.kinematics = kinematics;
    this.prevModulePositions = modulePositions;
    this.nextModulePositions = modulePositions;

    yaw = Rotation2d.kZero;
    pitch = Rotation2d.kZero;
    roll = Rotation2d.kZero;
    yawOffset = Rotation2d.kZero;
    pitchOffset = Rotation2d.kZero;
    rollOffset = Rotation2d.kZero;
  }

  public void setNextModulePositions(SwerveModulePosition[] nextModulePositions) {
    this.nextModulePositions = nextModulePositions;
  }

  @Override
  public void reset() {
    resetRequested = true;
  }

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

  @Override
  public void updateInputs() {
    if (resetRequested) {
      resetRequested = false;

      yaw = Rotation2d.kZero;
      pitch = Rotation2d.kZero;
      roll = Rotation2d.kZero;

      inputs.yawVelocity = 0;
      inputs.pitchVelocity = 0;
      inputs.rollVelocity = 0;
    } else {
      inputs.yawVelocity = kinematics.toTwist2d(prevModulePositions, nextModulePositions).dtheta;
      inputs.pitchVelocity = 0;
      inputs.rollVelocity = 0;

      yaw = yaw.rotateBy(Rotation2d.fromRadians(inputs.yawVelocity));
      pitch = pitch.rotateBy(Rotation2d.fromRadians(inputs.pitchVelocity));
      roll = yaw.rotateBy(Rotation2d.fromRadians(inputs.rollVelocity));
    }

    inputs.yaw = yaw.rotateBy(yawOffset);
    inputs.pitch = pitch.rotateBy(pitchOffset);
    inputs.roll = roll.rotateBy(rollOffset);

    prevModulePositions = nextModulePositions;

    super.updateInputs();
  }
}
