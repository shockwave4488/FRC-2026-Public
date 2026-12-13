package frc4488.robot.subsystems.drive;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.swerve.SwerveDrivetrain;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Notifier;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import frc4488.lib.drive.SwerveModuleParameters;
import frc4488.lib.drive.SwerveModuleParameters.ModulePosition;
import frc4488.robot.constants.Constants;
import java.util.HashMap;
import java.util.HashSet;
import java.util.Set;
import java.util.stream.Collectors;
import org.littletonrobotics.junction.Logger;

public class SwerveIOCTRE extends SwerveDrivetrain<TalonFX, TalonFX, CANcoder> implements SwerveIO {

  private final SwerveIOInputsAutoLogged inputs;
  private final HashMap<ModulePosition, ModuleIOInputsAutoLogged> moduleInputsMap = new HashMap<>();
  private final HashMap<ModulePosition, HashMap<String, StatusSignal<?>>> moduleStatusSignals;

  // Simulation
  private double lastTimestamp;
  private static final double SIMULATION_PERIOD = 0.004;

  public SwerveIOCTRE(
      SwerveDrivetrainConstants constants,
      SwerveModuleParameters moduleParameters[],
      SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
          moduleConstants[]) {
    super(TalonFX::new, TalonFX::new, CANcoder::new, constants, moduleConstants);
    inputs = new SwerveIOInputsAutoLogged();
    for (int i = 0; i < moduleParameters.length; i++) {
      moduleInputsMap.put(moduleParameters[i].Position, new ModuleIOInputsAutoLogged());
    }

    SwerveModule<TalonFX, TalonFX, CANcoder> modules[] = getModules();
    moduleStatusSignals = new HashMap<>();
    for (int i = 0; i < modules.length; i++) {
      HashMap<String, StatusSignal<?>> signals = new HashMap<>();
      TalonFX drive = modules[i].getDriveMotor();
      TalonFX steer = modules[i].getSteerMotor();

      signals.put("drivePosition", drive.getPosition());
      signals.put("driveStatorCurrent", drive.getStatorCurrent());
      signals.put("driveSupplyCurrent", drive.getSupplyCurrent());
      signals.put("driveInputVoltage", drive.getMotorVoltage());
      signals.put("turnStatorCurrent", steer.getStatorCurrent());
      signals.put("turnSupplyCurrent", steer.getSupplyCurrent());
      signals.put("turnInputVoltage", steer.getMotorVoltage());

      moduleStatusSignals.put(moduleParameters[i].Position, signals);
    }

    if (RobotBase.isSimulation()) {
      lastTimestamp = Timer.getTimestamp();
      Notifier simNotifier =
          new Notifier(
              () -> {
                final double timestamp = Timer.getTimestamp();
                double delta = timestamp - lastTimestamp;
                lastTimestamp = timestamp;

                updateSimState(delta, Constants.NOMINAL_BATTERY_VOLTAGE);
              });
      simNotifier.startPeriodic(SIMULATION_PERIOD);
    }
  }

  public void updateInputs() {
    SwerveDriveState state = getStateCopy();
    inputs.pose = state.Pose;
    inputs.speeds = state.Speeds;
    inputs.currentModuleStates = state.ModuleStates;
    inputs.targetModuleStates = state.ModuleTargets;
    inputs.heading = state.Pose.getRotation();
    inputs.inputsTimestamp = state.Timestamp;
    Logger.processInputs("Drive", inputs);
    for (ModulePosition position : ModulePosition.values()) {
      ModuleIOInputsAutoLogged inputs = moduleInputsMap.get(position);
      HashMap<String, StatusSignal<?>> signals = moduleStatusSignals.get(position);

      inputs.drivePosition = signals.get("drivePosition").getValueAsDouble();
      inputs.driveStatorCurrent = signals.get("driveStatorCurrent").getValueAsDouble();
      inputs.driveSupplyCurrent = signals.get("driveSupplyCurrent").getValueAsDouble();
      inputs.driveInputVoltage = signals.get("driveInputVoltage").getValueAsDouble();
      inputs.turnStatorCurrent = signals.get("turnStatorCurrent").getValueAsDouble();
      inputs.turnSupplyCurrent = signals.get("turnSupplyCurrent").getValueAsDouble();
      inputs.turnInputVoltage = signals.get("turnInputVoltage").getValueAsDouble();

      Logger.processInputs("Drive/" + position.getCompressedName(), inputs);
    }
  }

  public void applyRequest(SwerveRequest request) {
    setControl(request);
  }

  public void resetPose(Pose2d pose, boolean resetGyro) {
    super.resetPose(
        new Pose2d(
            pose.getTranslation(), resetGyro ? pose.getRotation() : inputs.pose.getRotation()));
  }

  public void resetPose(Pose2d pose) {
    resetPose(pose, false);
  }

  public Pose2d getPose() {
    return inputs.pose;
  }

  public ChassisVelocities getSpeeds() {
    return inputs.speeds;
  }

  public SwerveModuleVelocity[] getCurrentModuleStates() {
    return inputs.currentModuleStates;
  }

  public SwerveModuleVelocity[] getTargetModuleStates() {
    return inputs.targetModuleStates;
  }

  public Rotation2d getHeading() {
    return inputs.heading;
  }

  public double getInputTimestamp() {
    return Utils.currentTimeToFPGATime(inputs.inputsTimestamp);
  }

  public double getDrivePosition(ModulePosition position) {
    return moduleInputsMap.get(position).drivePosition;
  }

  public double getDriveStatorCurrent(ModulePosition position) {
    return moduleInputsMap.get(position).driveStatorCurrent;
  }

  public double getDriveSupplyCurrent(ModulePosition position) {
    return moduleInputsMap.get(position).driveSupplyCurrent;
  }

  public double getDriveInputVoltage(ModulePosition position) {
    return moduleInputsMap.get(position).driveInputVoltage;
  }

  public double getTurnStatorCurrent(ModulePosition position) {
    return moduleInputsMap.get(position).turnStatorCurrent;
  }

  public double getTurnSupplyCurrent(ModulePosition position) {
    return moduleInputsMap.get(position).turnSupplyCurrent;
  }

  public double getTurnInputVoltage(ModulePosition position) {
    return moduleInputsMap.get(position).turnInputVoltage;
  }

  public void consumeVisionEstimate(Pose2d pose, double timestamp, Matrix<N3, N1> std) {
    addVisionMeasurement(
        new Pose2d(pose.getTranslation(), inputs.heading), timestamp, std);
  }

  public void consumeVisionEstimate(Pose2d pose, double timestamp) {
    addVisionMeasurement(new Pose2d(pose.getTranslation(), inputs.heading), timestamp);
  }

  public void consumeVisionEstimate(Pose2d pose) {
    consumeVisionEstimate(pose, Timer.getTimestamp());
  }

  @Override
  public Set<StatusSignal<?>> getStatusSignals() {
    Set<StatusSignal<?>> combined = new HashSet<>();
    for (ModulePosition position : ModulePosition.values()) {
      combined.addAll(
          moduleStatusSignals.get(position).values().stream().collect(Collectors.toSet()));
    }
    return combined;
  }
}
