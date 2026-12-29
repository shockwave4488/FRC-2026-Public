package frc4488.robot.subsystems.drive;

import static frc4488.robot.constants.Constants.TAU;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.system.plant.DCMotor;
import frc4488.lib.devices.Conductor;
import frc4488.lib.devices.motors.Motor;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.drive.SwerveModuleParameters;
import frc4488.lib.drive.SwerveModuleParameters.ModulePosition;
import frc4488.lib.hardwareio.AbsoluteEncoderIO;
import frc4488.lib.hardwareio.GenericIO;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.logging.LogFile;
import frc4488.lib.logging.LogLevel;
import frc4488.lib.logging.LogManager;
import frc4488.lib.math.RobotParameters;
import frc4488.lib.misc.Timed;
import frc4488.lib.misc.Util;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.sensors.absoluteencoder.AbsoluteEncoderType;
import frc4488.robot.subsystems.SStoppable;
import java.util.HashSet;
import java.util.Set;
import org.littletonrobotics.junction.Logger;

public class SwerveModule implements SStoppable, GenericIO {
  private final ModulePosition modulePosition;
  private final Translation2d moduleLocation;
  private final LogFile log;

  private final Motor driveMotor;
  private final Motor turnMotor;
  private final AbsoluteEncoderIO encoder;
  private final boolean needsZeroing;

  private SwerveModuleState desiredState;

  public SwerveModule(
      SwerveModuleParameters moduleParams,
      RobotParameters robotParams,
      PreferencesParser prefs,
      Conductor conductor,
      LogManager logger) {
    this.modulePosition = moduleParams.Position;
    this.moduleLocation = new Translation2d(moduleParams.X, moduleParams.Y);
    this.log = logger.getLogFile("SwerveModules/" + moduleParams.Position.getCompressedName());

    driveMotor =
        moduleParams.MotorType.createSimulatable(
            "Drive/" + moduleParams.Position.getCompressedName() + "/drive",
            moduleParams.DriveMotorId,
            moduleParams.CanBus,
            true,
            true,
            false,
            DCMotor.getKrakenX60Foc(robotParams.WheelNumMotors),
            0.3,
            0,
            7,
            7,
            false,
            false);

    turnMotor =
        moduleParams.MotorType.createSimulatable(
            "Drive/" + moduleParams.Position.getCompressedName() + "/turn",
            moduleParams.TurnMotorId,
            moduleParams.CanBus,
            false,
            true,
            false,
            DCMotor.getFalcon500(1),
            0.001,
            0,
            1,
            1,
            false,
            false);

    encoder =
        moduleParams.EncoderType.create(
            moduleParams.EncoderId,
            moduleParams.CanBus,
            moduleParams.EncoderZero * TAU,
            false,
            "Drive/" + moduleParams.Position.getCompressedName() + "/encoder");

    boolean success = true;

    success &=
        driveMotor.batchConfig(
            () -> {
              driveMotor.configGearRatio(moduleParams.DriveGearRatio);
              driveMotor.configLinearRadius(robotParams.WheelRadius);
              driveMotor.configStatorCurrentLimit(robotParams.WheelCurrentLimit);
              driveMotor.configSupplyCurrentLimit(
                  prefs.getDouble("SwerveModuleDriveLowerSupplyCurrentLimit"),
                  prefs.getDouble("SwerveModuleDriveHigherSupplyCurrentLimit"),
                  prefs.getDouble("SwerveModuleDriveHigherSupplyCurrentLimitTime"));
              applyDrivePIDInternal(true, prefs);
            });

    if (driveMotor instanceof TalonFXMotor talonDriveMotor) {
      success &= Util.retry(() -> talonDriveMotor.configPositionUpdateFrequency(100), 5);
      success &= Util.retry(() -> talonDriveMotor.configVelocityUpdateFrequency(100), 5);
    }

    needsZeroing =
        !(moduleParams.EncoderType == AbsoluteEncoderType.CAN && turnMotor instanceof TalonFXMotor);

    turnMotor.batchConfig(
        () -> {
          if (needsZeroing) {
            turnMotor.configGearRatio(moduleParams.TurnGearRatio);
          } else {
            ((TalonFXMotor) turnMotor)
                .configEncoderSource(
                    FeedbackSensorSourceValue.RemoteCANcoder,
                    moduleParams.EncoderId,
                    0,
                    moduleParams.TurnGearRatio);
          }
          turnMotor.configPID(
              prefs.getDouble("SwerveModuleTurnP"),
              prefs.getDouble("SwerveModuleTurnI"),
              prefs.getDouble("SwerveModuleTurnD"));
          turnMotor.configSupplyCurrentLimit(
              prefs.getDouble("SwerveModuleTurnLowerSupplyCurrentLimit"),
              prefs.getDouble("SwerveModuleTurnHigherSupplyCurrentLimit"),
              prefs.getDouble("SwerveModuleTurnHigherSupplyCurrentLimitTime"));
          turnMotor.configInverted(
              prefs.tryGetValue(prefs::getBoolean, "SwerveModuleTurnInverted", true));
        });

    if (turnMotor instanceof TalonFXMotor talonTurnMotor) {
      success &= Util.retry(() -> talonTurnMotor.configPositionUpdateFrequency(100), 5);
      success &= Util.retry(() -> talonTurnMotor.configVelocityUpdateFrequency(100), 5);
    }

    if (!success) {
      log.println(LogLevel.ERROR_CONSOLE, "Failed to initialize module: " + moduleParams.Position);
    }

    if (conductor != null) {
      if (driveMotor instanceof TalonFXMotor talonDriveMotor) {
        conductor.addInstrument(talonDriveMotor, true);
      }
      if (turnMotor instanceof TalonFXMotor talonTurnMotor) {
        conductor.addInstrument(talonTurnMotor, true);
      }
    }

    log.setDefaultFrequency(3)
        .addTracker("Desired Speed", () -> desiredState.speedMetersPerSecond)
        .addTracker("Desired Angle", () -> desiredState.angle.getRotations())
        .addTracker("Actual Speed", this::getDriveVelocity)
        .addTracker("Actual Angle", this::getAngleMod)
        .addTracker("Encoder Angle", () -> encoder.getAngle() / TAU);

    driveMotor.onStart();
    turnMotor.onStart();
  }

  public boolean applyDrivePID(boolean foc, PreferencesParser prefs) {
    return driveMotor.batchConfig(() -> applyDrivePIDInternal(foc, prefs));
  }

  private void applyDrivePIDInternal(boolean foc, PreferencesParser prefs) {
    if (foc) {
      driveMotor.configFieldOrientedControl(true);
      driveMotor.configPID(
          prefs.getDouble("SwerveModuleFOCP"),
          prefs.getDouble("SwerveModuleFOCI"),
          prefs.getDouble("SwerveModuleFOCD"));
      driveMotor.configFeedforward(
          prefs.tryGetValue(prefs::getDouble, "SwerveModuleFOCS", 0.0), 0.0, 0.0);
    } else {
      driveMotor.configPID(
          prefs.getDouble("SwerveModuleDriveP"),
          prefs.getDouble("SwerveModuleDriveI"),
          prefs.getDouble("SwerveModuleDriveD"));
      driveMotor.configFeedforward(
          0.0, prefs.tryGetValue(prefs::getDouble, "SwerveModuleDriveV", 0.0), 0.0);
    }
  }

  public boolean getFieldOrientedControlEnabled() {
    return driveMotor.getFieldOrientedControlEnabled();
  }

  public ModulePosition getRobotPosition() {
    return modulePosition;
  }

  public Translation2d getLocation() {
    return moduleLocation;
  }

  /**
   * @return The velocity of the drive motor and position of the turn motor with a timestamp
   */
  public Timed<SwerveModulePosition> getPosition() {
    return new Timed<>(
        driveMotor.getPositionTimestamp(),
        new SwerveModulePosition(
            driveMotor.getPosition(), Rotation2d.fromRotations(getAngleMod())));
  }

  /**
   * @return The velocity of the drive motor in m/s
   */
  public double getDriveVelocity() {
    return driveMotor.getVelocity();
  }

  /**
   * @return The position of the turn motor in rotations
   */
  public double getAngle() {
    return turnMotor.getPosition();
  }

  /**
   * @return The position of the turn motor in rotations, in [0, 1]
   */
  public double getAngleMod() {
    return MathUtil.inputModulus(getAngle(), 0, 1);
  }

  public void setDesiredState(SwerveModuleState desiredState) {
    desiredState.optimize(Rotation2d.fromRotations(getAngleMod()));
    this.desiredState = desiredState;

    driveMotor.setTargetVelocity(desiredState.speedMetersPerSecond);
    turnMotor.setTargetPosition(
        turnMotor.getPosition()
            + MathUtil.inputModulus(
                desiredState.angle.getRotations() - turnMotor.getPosition(), -0.5, 0.5));
  }

  public void setSysIdAngle(Rotation2d desiredAngle) {
    turnMotor.setTargetPosition(
        turnMotor.getPosition()
            + MathUtil.inputModulus(
                desiredAngle.getRotations() - turnMotor.getPosition(), -0.5, 0.5));
  }

  public SwerveModuleState getDesiredState() {
    return desiredState;
  }

  public void setDriveVoltage(double volts) {
    driveMotor.setVoltage(volts);
  }

  public SwerveModuleState getCurrentState() {
    return new SwerveModuleState(getDriveVelocity(), Rotation2d.fromRotations(getAngle()));
  }

  public boolean isEncoderConnected() {
    return Double.isFinite(encoder.getAngleRaw());
  }

  public void zeroSensors() {
    if (needsZeroing) {
      Util.retry(() -> turnMotor.configRelativeZero(encoder.getAngle() / TAU), 5);
    }
  }

  @Override
  public void onStart() {}

  @Override
  public void onStop() {
    driveMotor.onStop();
    turnMotor.onStop();
  }

  @Override
  public void onSStop(boolean robotEnabled) {
    driveMotor.onSStop(robotEnabled);
    turnMotor.onSStop(robotEnabled);
  }

  @Override
  public void onSRestart(boolean robotEnabled) {
    driveMotor.onSRestart(robotEnabled);
    turnMotor.onSRestart(robotEnabled);
  }

  public void updateSmartDashboard() {
    double desiredAngle = MathUtil.inputModulus(desiredState.angle.getRotations(), 0, 1);

    LeveledSmartDashboard.INFO.putNumber(
        modulePosition + " Desired Speed (m/s)", desiredState.speedMetersPerSecond);
    LeveledSmartDashboard.INFO.putNumber(modulePosition + " Desired Angle (rot)", desiredAngle);

    LeveledSmartDashboard.INFO.putNumber(
        modulePosition + " Actual Speed (m/s)", getDriveVelocity());
    LeveledSmartDashboard.INFO.putNumber(modulePosition + " Actual Angle Mod (rot)", getAngleMod());
    LeveledSmartDashboard.INFO.putNumber(modulePosition + " Actual Angle (rot)", getAngle());

    LeveledSmartDashboard.INFO.putNumber(
        modulePosition + " Absolute Angle (rot)", encoder.getAngle() / TAU);
    LeveledSmartDashboard.INFO.putNumber(
        modulePosition + " Absolute Angle Raw (rot)", encoder.getAngleRaw() / TAU);

    Logger.recordOutput(
        "Drive/" + modulePosition + "/target speed", desiredState.speedMetersPerSecond);
    Logger.recordOutput("Drive/" + modulePosition + "/target angle", desiredAngle);
  }

  @Override
  public Set<StatusSignal<?>> getStatusSignals() {
    Set<StatusSignal<?>> signals = new HashSet<>();
    for (GenericIO io : new GenericIO[] {driveMotor, turnMotor, encoder}) {
      Set<StatusSignal<?>> ioSignals = io.getStatusSignals();
      if (ioSignals != null) {
        signals.addAll(ioSignals);
      }
    }
    return signals;
  }

  @Override
  public void updateInputs() {
    driveMotor.updateInputs();
    turnMotor.updateInputs();
    encoder.updateInputs();
  }
}
