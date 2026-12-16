package frc4488.lib.sensors.gyro;

import edu.wpi.first.math.geometry.Rotation2d;
import frc4488.lib.hardwareio.GenericIO;
import frc4488.lib.hardwareio.GyroIOInputsAutoLogged;
import org.littletonrobotics.junction.Logger;

public abstract class GyroIO implements GenericIO {

  protected final String name;
  protected final GyroIOInputsAutoLogged inputs;

  public GyroIO(String name) {
    this.name = name;
    this.inputs = new GyroIOInputsAutoLogged();
  }

  public void updateInputs() {
    Logger.processInputs(name, inputs);
  }

  public Rotation2d getYaw() {
    return inputs.yaw;
  }

  public Rotation2d getYawRaw() {
    return inputs.yaw.minus(getYawOffset());
  }

  public Rotation2d getPitch() {
    return inputs.pitch;
  }

  public Rotation2d getPitchRaw() {
    return inputs.pitch.minus(getPitchOffset());
  }

  public Rotation2d getRoll() {
    return inputs.roll;
  }

  public Rotation2d getRollRaw() {
    return inputs.roll.minus(getRollOffset());
  }

  public double getYawVelocity() {
    return inputs.yawVelocity;
  }

  public double getPitchVelocity() {
    return inputs.pitchVelocity;
  }

  public double getRollVelocity() {
    return inputs.rollVelocity;
  }

  public abstract void reset();

  public abstract void setYawOffset(Rotation2d offset);

  public abstract Rotation2d getYawOffset();

  public abstract void setPitchOffset(Rotation2d offset);

  public abstract Rotation2d getPitchOffset();

  public abstract void setRollOffset(Rotation2d offset);

  public abstract Rotation2d getRollOffset();
}
