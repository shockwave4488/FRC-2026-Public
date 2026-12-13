package frc4488.robot.subsystems.drive;

import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import frc4488.lib.drive.SwerveModuleParameters.ModulePosition;
import frc4488.lib.hardwareio.GenericIO;
import org.littletonrobotics.junction.AutoLog;

public interface SwerveIO extends GenericIO {

  @AutoLog
  public class SwerveIOInputs {
    public SwerveModuleVelocity currentModuleStates[];
    public SwerveModuleVelocity targetModuleStates[];
    public ChassisVelocities speeds;
    public Pose2d pose;
    public Rotation2d heading;
    public double inputsTimestamp;
  }

  @AutoLog
  public class ModuleIOInputs {
    public double drivePosition;
    public double driveStatorCurrent;
    public double driveSupplyCurrent;
    public double driveInputVoltage;
    public double turnStatorCurrent;
    public double turnSupplyCurrent;
    public double turnInputVoltage;
  }

  public void applyRequest(SwerveRequest request);

  public void resetPose(Pose2d pose, boolean resetGyro);

  public void resetPose(Pose2d pose);

  public Pose2d getPose();

  public ChassisVelocities getSpeeds();

  public SwerveModuleVelocity[] getCurrentModuleStates();

  public SwerveModuleVelocity[] getTargetModuleStates();

  public Rotation2d getHeading();

  public double getInputTimestamp();

  public double getDrivePosition(ModulePosition position);

  public double getDriveStatorCurrent(ModulePosition position);

  public double getDriveSupplyCurrent(ModulePosition position);

  public double getDriveInputVoltage(ModulePosition position);

  public double getTurnStatorCurrent(ModulePosition position);

  public double getTurnSupplyCurrent(ModulePosition position);

  public double getTurnInputVoltage(ModulePosition position);

  public void consumeVisionEstimate(Pose2d pose, double timestamp, Matrix<N3, N1> std);

  public void consumeVisionEstimate(Pose2d pose, double timestamp);

  public void consumeVisionEstimate(Pose2d pose);
}
