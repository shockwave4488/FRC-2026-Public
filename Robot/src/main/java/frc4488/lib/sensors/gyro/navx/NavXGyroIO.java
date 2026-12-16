package frc4488.lib.sensors.gyro.navx;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.SPI;
import frc4488.lib.hardwareio.ReplayGyroIO;
import frc4488.lib.hardwareio.SimGyroIO;
import frc4488.lib.sensors.gyro.GyroIO;
import frc4488.robot.constants.Constants;

public class NavXGyroIO extends GyroIO {

  public static GyroIO create(String name, SPI.Port port) {
    if (Constants.IS_REPLAY) {
      return new ReplayGyroIO(name);
    } else {
      return new NavXGyroIO(name, port);
    }
  }

  public static GyroIO createSimulatable(
      String name,
      SPI.Port port,
      SwerveDriveKinematics kinematics,
      SwerveModulePosition[] modulePositions) {
    if (Constants.IS_REPLAY) {
      return new ReplayGyroIO(name);
    } else if (RobotBase.isSimulation()) {
      return new SimGyroIO(name, kinematics, modulePositions);
    } else {
      return new NavXGyroIO(name, port);
    }
  }

  private final NavX navX;

  private NavXGyroIO(String name, SPI.Port port) {
    super(name);
    navX = new NavX(port);
  }

  @Override
  public void reset() {
    navX.reset();
  }

  @Override
  public void setYawOffset(Rotation2d offset) {
    navX.setYawAdjustment(offset);
  }

  @Override
  public Rotation2d getYawOffset() {
    return navX.getYawAdjustment();
  }

  @Override
  public void setPitchOffset(Rotation2d offset) {
    navX.setPitchAdjustment(offset);
  }

  @Override
  public Rotation2d getPitchOffset() {
    return navX.getPitchAdjustment();
  }

  @Override
  public void setRollOffset(Rotation2d offset) {
    navX.setRollAdjustment(offset);
  }

  @Override
  public Rotation2d getRollOffset() {
    return navX.getRollAdjustment();
  }

  @Override
  public void updateInputs() {
    inputs.yaw = navX.getYaw();
    inputs.pitch = navX.getPitch();
    inputs.roll = navX.getRoll();
    inputs.yawVelocity = navX.getYawRateRadiansPerSec();
    inputs.pitchVelocity = Math.toRadians(navX.getPitchRateDegreesPerSec());
    inputs.rollVelocity = Math.toRadians(navX.getRollRateDegreesPerSec());
    super.updateInputs();
  }
}
