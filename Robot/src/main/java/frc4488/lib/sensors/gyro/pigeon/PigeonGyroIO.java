package frc4488.lib.sensors.gyro.pigeon;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.hardware.Pigeon2;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.RobotBase;
import frc4488.lib.hardwareio.ReplayGyroIO;
import frc4488.lib.hardwareio.SimGyroIO;
import frc4488.lib.sensors.gyro.GyroIO;
import frc4488.robot.constants.Constants;

public class PigeonGyroIO extends GyroIO {
  public static GyroIO create(String name, int id, String canbus) {
    if (Constants.IS_REPLAY) {
      return new ReplayGyroIO(name);
    } else {
      return new PigeonGyroIO(name, id, canbus);
    }
  }

  public static GyroIO createSimulatable(
      String name,
      int id,
      String canbus,
      SwerveDriveKinematics kinematics,
      SwerveModulePosition[] modulePositions) {
    if (Constants.IS_REPLAY) {
      return new ReplayGyroIO(name);
    } else if (RobotBase.isSimulation()) {
      return new SimGyroIO(name, kinematics, modulePositions);
    } else {
      return new PigeonGyroIO(name, id, canbus);
    }
  }

  private final Pigeon2 pigeon;
  private Rotation2d yawOffset;
  private Rotation2d pitchOffset;
  private Rotation2d rollOffset;

  private PigeonGyroIO(String name, int deviceId, String canbus) {
    super(name);
    pigeon = new Pigeon2(deviceId, new CANBus(canbus));
    yawOffset = Rotation2d.kZero;
    pitchOffset = Rotation2d.kZero;
    rollOffset = Rotation2d.kZero;
  }

  @Override
  public void reset() {
    pigeon.reset();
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
    inputs.yaw = pigeon.getRotation2d().rotateBy(yawOffset);
    inputs.pitch = new Rotation2d(pigeon.getRotation3d().getY()).rotateBy(pitchOffset);
    inputs.roll = new Rotation2d(pigeon.getRotation3d().getX()).rotateBy(rollOffset);
    inputs.yawVelocity = pigeon.getAngularVelocityZDevice().getValue().in(Units.RadiansPerSecond);
    inputs.pitchVelocity = pigeon.getAngularVelocityYDevice().getValue().in(Units.RadiansPerSecond);
    inputs.rollVelocity = pigeon.getAngularVelocityXDevice().getValue().in(Units.RadiansPerSecond);
    super.updateInputs();
  }
}
