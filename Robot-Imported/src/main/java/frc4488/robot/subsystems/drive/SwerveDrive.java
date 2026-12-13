package frc4488.robot.subsystems.drive;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CANcoderConfiguration;
import com.ctre.phoenix6.configs.Pigeon2Configuration;
import com.ctre.phoenix6.configs.Slot0Configs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants.ClosedLoopOutputType;
import com.ctre.phoenix6.swerve.SwerveModuleConstantsFactory;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentric;
import com.ctre.phoenix6.swerve.SwerveRequest.FieldCentricFacingAngle;
import com.ctre.phoenix6.swerve.SwerveRequest.RobotCentric;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.util.Pair;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.kinematics.ChassisVelocities;
import org.wpilib.math.kinematics.SwerveModuleVelocity;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.networktables.DoubleArrayPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.framework.RobotBase;
import org.wpilib.system.Timer;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.Command;
import org.wpilib.command2.RunCommand;
import org.wpilib.command2.SubsystemBase;
import frc4488.lib.dashboard.gui.FieldWidget.FieldYear;
import frc4488.lib.drive.SwerveModuleParameters;
import frc4488.lib.drive.SwerveModuleParameters.ModulePosition;
import frc4488.lib.math.RobotParameters;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.constants.Constants;
import java.util.Arrays;
import java.util.HashSet;
import java.util.Iterator;
import java.util.Optional;
import java.util.Set;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class SwerveDrive extends ShockwaveSubsystemBase {

  private final SwerveIO swerveIO;
  // Gyro = heading control, Field = rotation speed control
  private final SwerveRequest.FieldCentricFacingAngle gyroRelativeRequest;
  private final SwerveRequest.FieldCentric fieldRelativeRequest;
  private final SwerveRequest.RobotCentric robotRelativeRequest;

  public final double MAX_TRANSLATIONAL_VELOCITY;
  public final double MAX_ROTATIONAL_VELOCITY;

  // In meters per second
  private Optional<Double> targetXSpeed = Optional.empty();
  private Optional<Double> targetYSpeed = Optional.empty();
  // In radians, heading or rotation speed
  private Optional<Double> targetRotation = Optional.empty();

  private DriveRelativeTo relativeTo = DriveRelativeTo.GYRO;

  public final SubsystemBase translationRequirement = childRequirement();
  public final SubsystemBase rotationRequirement = childRequirement();

  private static final double KV_SIMULATION_CONSTANT = 1.02;
  private static final double SIMULATION_DRIVE_FRICTION_VOLTS = 0.2;
  private static final double SIMULATION_STEER_FRICTION_VOLTS = 0.2;
  private static final double SIMULATION_DRIVE_INERTIA = 0.001;
  private static final double SIMULATION_STEER_INERTIA = 0.001;

  private final DoubleArrayPublisher posePub;

  public final Set<Integer> visibleTagIDs = new HashSet<>();

  public SwerveDrive(PreferencesParser prefs) {
    RobotParameters robotParams = RobotParameters.fromPrefs(prefs);
    SwerveModuleParameters[] swerveParameters =
        SwerveModuleParameters.getAllFromJson(prefs.getJsonObject("SwerveParameters"), robotParams);

    double maxRatio =
        Arrays.stream(swerveParameters)
            .mapToDouble(module -> module.DriveGearRatio)
            .max()
            .getAsDouble();

    double maxModuleDistance =
        Arrays.stream(swerveParameters)
            .mapToDouble(module -> Math.hypot(module.X, module.Y))
            .max()
            .getAsDouble();

    MAX_TRANSLATIONAL_VELOCITY =
        robotParams.WheelRadius
            * Math.PI
            * 2
            * (Rotation2d.fromRadians(robotParams.getWheelMotor().freeSpeed).getRotations()
                / maxRatio);

    MAX_ROTATIONAL_VELOCITY = MAX_TRANSLATIONAL_VELOCITY / maxModuleDistance;

    TalonFXConfiguration driveSupplyLimits = new TalonFXConfiguration();
    driveSupplyLimits.CurrentLimits.SupplyCurrentLimitEnable = true;
    driveSupplyLimits.CurrentLimits.SupplyCurrentLowerLimit =
        prefs.getDouble("SwerveModuleDriveLowerSupplyCurrentLimit");
    driveSupplyLimits.CurrentLimits.SupplyCurrentLimit =
        prefs.getDouble("SwerveModuleDriveHigherSupplyCurrentLimit");
    driveSupplyLimits.CurrentLimits.SupplyCurrentLowerTime =
        prefs.getDouble("SwerveModuleDriveHigherSupplyCurrentLimitTime");

    TalonFXConfiguration turnSupplyLimits = new TalonFXConfiguration();
    turnSupplyLimits.CurrentLimits.SupplyCurrentLimitEnable = true;
    turnSupplyLimits.CurrentLimits.SupplyCurrentLowerLimit =
        prefs.getDouble("SwerveModuleTurnLowerSupplyCurrentLimit");
    turnSupplyLimits.CurrentLimits.SupplyCurrentLimit =
        prefs.getDouble("SwerveModuleTurnHigherSupplyCurrentLimit");
    turnSupplyLimits.CurrentLimits.SupplyCurrentLowerTime =
        prefs.getDouble("SwerveModuleTurnHigherSupplyCurrentLimitTime");

    boolean foc = prefs.tryGetValue(prefs::getDouble, "SwerveModuleDriveV", 0.0) == 0;
    SwerveModuleConstantsFactory<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        baseModule =
            new SwerveModuleConstantsFactory<
                    TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>()
                .withDriveMotorGains(
                    new Slot0Configs()
                        .withKP(prefs.getDouble("SwerveModuleDriveP"))
                        .withKI(prefs.getDouble("SwerveModuleDriveI"))
                        .withKD(prefs.getDouble("SwerveModuleDriveD"))
                        .withKV(
                            RobotBase.isSimulation() && !foc
                                ? KV_SIMULATION_CONSTANT / maxRatio
                                : prefs.tryGetValue(prefs::getDouble, "SwerveModuleDriveV", 0.0))
                        .withKS(prefs.tryGetValue(prefs::getDouble, "SwerveModuleDriveS", 0.0)))
                .withSteerMotorGains(
                    new Slot0Configs()
                        .withKP(prefs.getDouble("SwerveModuleTurnP"))
                        .withKI(prefs.getDouble("SwerveModuleTurnI"))
                        .withKD(prefs.getDouble("SwerveModuleTurnD")))
                .withDriveMotorClosedLoopOutput(
                    foc ? ClosedLoopOutputType.TorqueCurrentFOC : ClosedLoopOutputType.Voltage)
                .withSteerMotorClosedLoopOutput(ClosedLoopOutputType.Voltage)
                .withDriveMotorInitialConfigs(driveSupplyLimits)
                .withSteerMotorInitialConfigs(turnSupplyLimits)
                .withSlipCurrent(robotParams.WheelCurrentLimit)
                .withWheelRadius(robotParams.WheelRadius)
                .withDriveFrictionVoltage(SIMULATION_DRIVE_FRICTION_VOLTS)
                .withSteerFrictionVoltage(SIMULATION_STEER_FRICTION_VOLTS)
                .withDriveInertia(SIMULATION_DRIVE_INERTIA)
                .withSteerInertia(SIMULATION_STEER_INERTIA)
                .withSpeedAt12Volts(MAX_TRANSLATIONAL_VELOCITY);

    @SuppressWarnings("unchecked")
    SwerveModuleConstants<TalonFXConfiguration, TalonFXConfiguration, CANcoderConfiguration>
        moduleConstants[] = new SwerveModuleConstants[swerveParameters.length];

    for (int i = 0; i < swerveParameters.length; i++) {
      SwerveModuleParameters moduleParams = swerveParameters[i];

      moduleConstants[i] =
          baseModule
              .createModuleConstants(
                  moduleParams.TurnMotorId,
                  moduleParams.DriveMotorId,
                  moduleParams.EncoderId,
                  moduleParams.EncoderZero,
                  moduleParams.X,
                  moduleParams.Y,
                  false,
                  prefs.tryGetValue(prefs::getBoolean, "SwerveModuleTurnInverted", false),
                  false)
              .withDriveMotorGearRatio(moduleParams.DriveGearRatio)
              .withSteerMotorGearRatio(moduleParams.TurnGearRatio)
              .withCouplingGearRatio(moduleParams.CouplingGearRatio);
    }

    Pigeon2Configuration gyroConfig = new Pigeon2Configuration();
    gyroConfig.MountPose.MountPoseYaw = prefs.getDouble("GyroAdjustment");

    SwerveDrivetrainConstants swerveConstants =
        new SwerveDrivetrainConstants()
            .withNetwork(new CANBus(swerveParameters[0].CanBus))
            .withPigeon2Id(prefs.getInt("PigeonGyroCanID"))
            .withPigeon2Configs(gyroConfig);

    swerveIO = new SwerveIOCTRE(swerveConstants, swerveParameters, moduleConstants);

    registerIO(swerveIO);

    gyroRelativeRequest =
        new FieldCentricFacingAngle()
            .withDriveRequestType(DriveRequestType.Velocity)
            .withHeadingPID(
                prefs.getDouble("AutoTurnP"),
                prefs.getDouble("AutoTurnI"),
                prefs.getDouble("AutoTurnD"))
            .withRotationalDeadband(0.075);
    fieldRelativeRequest = new FieldCentric().withDriveRequestType(DriveRequestType.Velocity);
    robotRelativeRequest = new RobotCentric().withDriveRequestType(DriveRequestType.Velocity);

    posePub =
        NetworkTableInstance.getDefault()
            .getDoubleArrayTopic("/SmartDashboard/Field/Robot")
            .publish();
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void postCommandScheduler() {
    targetXSpeed.ifPresent(value -> Logger.recordOutput("xSpeed", value));
    targetYSpeed.ifPresent(value -> Logger.recordOutput("ySpeed", value));
    targetRotation.ifPresent(value -> Logger.recordOutput("rot", value));

    targetXSpeed.ifPresentOrElse(value -> {}, () -> targetXSpeed = Optional.of(0.0));
    targetYSpeed.ifPresentOrElse(value -> {}, () -> targetYSpeed = Optional.of(0.0));
    // Field Relative heading mode
    if (relativeTo == DriveRelativeTo.GYRO && targetRotation.isPresent()) {
      swerveIO.applyRequest(
          gyroRelativeRequest
              .withVelocityX(targetXSpeed.get())
              .withVelocityY(targetYSpeed.get())
              .withTargetDirection(Rotation2d.fromRadians(targetRotation.get())));
    }
    // Field Relative w/ Robot relative rotation or Field Relative with no rotational velocity
    else if (relativeTo != DriveRelativeTo.ROBOT) {
      targetRotation.ifPresentOrElse(value -> {}, () -> targetRotation = Optional.of(0.0));
      swerveIO.applyRequest(
          fieldRelativeRequest
              .withVelocityX(targetXSpeed.get())
              .withVelocityY((targetYSpeed.get()))
              .withRotationalRate(targetRotation.get()));
    }
    // Robot Relative mode
    else {
      targetRotation.ifPresentOrElse(value -> {}, () -> targetRotation = Optional.of(0.0));
      swerveIO.applyRequest(
          robotRelativeRequest
              .withVelocityX(targetXSpeed.get())
              .withVelocityY(targetYSpeed.get())
              .withRotationalRate(targetRotation.get()));
    }
    targetXSpeed = Optional.empty();
    targetYSpeed = Optional.empty();
    targetRotation = Optional.empty();

    // push robot pose and visible tags to friendly dashboard
    Pose2d pose = swerveIO.getPose();
    posePub.set(new double[] {pose.getX(), pose.getY(), pose.getRotation().getDegrees()});
    for (int i = 1;
        i <= FieldYear.getField(Constants.DEFAULT_FIELD).getTags().size();
        i++) {
      double[] defaultPoseArray = {44.0, 88.0, 0.0}; // Offscreen
      Telemetry.log("Field/Tag# " + i, defaultPoseArray);
    }
    Iterator<Integer> tagIterator = visibleTagIDs.iterator();
    while (tagIterator.hasNext()) {
      int tagID = tagIterator.next();
      Pose2d tagPose =
          FieldYear.getField(Constants.DEFAULT_FIELD)
              .getTagPose(tagID)
              .get()
              .toPose2d();
      Telemetry.log(
          "Field/Tag# " + tagID,
          new double[] {tagPose.getX(), tagPose.getY(), tagPose.getRotation().getDegrees()});
    }
  }

  @Override
  public void periodic() {
    visibleTagIDs.clear();
  }

  public void toggleRelativeTo() {
    relativeTo = relativeTo == DriveRelativeTo.ROBOT ? DriveRelativeTo.GYRO : DriveRelativeTo.ROBOT;
  }

  public void setRelativeTo(DriveRelativeTo relativeTo) {
    this.relativeTo = relativeTo;
  }

  public Pose2d getPose() {
    return swerveIO.getPose();
  }

  public ChassisVelocities getSpeeds() {
    return swerveIO.getSpeeds();
  }

  public SwerveModuleVelocity[] getCurrentModuleStates() {
    return swerveIO.getCurrentModuleStates();
  }

  public SwerveModuleVelocity[] getTargetModuleStates() {
    return swerveIO.getTargetModuleStates();
  }

  public Rotation2d getHeading() {
    return swerveIO.getHeading();
  }

  public double getInputTimestamp() {
    return swerveIO.getInputTimestamp();
  }

  public double getDrivePosition(ModulePosition position) {
    return swerveIO.getDrivePosition(position);
  }

  public double getDriveStatorCurrent(ModulePosition position) {
    return swerveIO.getDriveStatorCurrent(position);
  }

  public double getDriveSupplyCurrent(ModulePosition position) {
    return swerveIO.getDriveSupplyCurrent(position);
  }

  public double getDriveInputVoltage(ModulePosition position) {
    return swerveIO.getDriveInputVoltage(position);
  }

  public double getTurnStatorCurrent(ModulePosition position) {
    return swerveIO.getTurnStatorCurrent(position);
  }

  public double getTurnSupplyCurrent(ModulePosition position) {
    return swerveIO.getTurnSupplyCurrent(position);
  }

  public double getTurnInputVoltage(ModulePosition position) {
    return swerveIO.getTurnInputVoltage(position);
  }

  // Pose origin changed to field-center in 2027 (comment can be removed later)
  public void consumeVisionEstimate(Pose2d pose, double timestamp, Matrix<N3, N1> std) {
    if (Math.abs(pose.getX()) < Constants.DEFAULT_FIELD.width
        && Math.abs(pose.getY()) < Constants.DEFAULT_FIELD.height) {
      swerveIO.consumeVisionEstimate(pose, timestamp, std);
    }
  }

  public void consumeVisionEstimate(Pose2d pose, double timestamp) {
    if (Math.abs(pose.getX()) < Constants.DEFAULT_FIELD.width
        && Math.abs(pose.getY()) < Constants.DEFAULT_FIELD.height) {
      swerveIO.consumeVisionEstimate(pose, timestamp);
    }
  }

  public void consumeVisionEstimate(Pose2d pose) {
    if (Math.abs(pose.getX()) < Constants.DEFAULT_FIELD.width
        && Math.abs(pose.getY()) < Constants.DEFAULT_FIELD.height) {
      swerveIO.consumeVisionEstimate(pose, Timer.getTimestamp());
    }
  }

  public Command defaultTranslationCommand(Supplier<Pair<Double, Double>> stickInput) {
    return new RunCommand(
            () -> {
              Pair<Double, Double> values = stickInput.get();
              targetXSpeed = Optional.of(values.getFirst() * MAX_TRANSLATIONAL_VELOCITY);
              targetYSpeed = Optional.of(values.getSecond() * MAX_TRANSLATIONAL_VELOCITY);
            },
            translationRequirement)
        .withName("Swerve Translation Default Command");
  }

  public Command defaultRotationCommand(Supplier<Pair<Double, Double>> stickInput) {
    return new RunCommand(
            () -> {
              Pair<Double, Double> values = stickInput.get();
              if (relativeTo == DriveRelativeTo.GYRO) {
                double rotYValue = values.getFirst();
                double rotXValue = values.getSecond() * -1;

                if ((rotXValue == 0) && (rotYValue == 0)) {
                  targetRotation = Optional.empty();
                  return;
                }

                double theta = Math.atan2(rotYValue, rotXValue);

                theta -= (Math.PI / 2);
                if (theta < -Math.PI) {
                  theta += Constants.TAU;
                }

                targetRotation = Optional.of(theta);
              } else {
                targetRotation = Optional.of(values.getSecond() * MAX_ROTATIONAL_VELOCITY);
              }
            },
            rotationRequirement)
        .withName("Swerve Rotation Default Command");
  }

  public void resetPose(Pose2d pose, boolean resetGyro) {
    swerveIO.resetPose(pose, resetGyro);
  }

  public void resetPose(Pose2d pose) {
    swerveIO.resetPose(pose);
  }

  public void setTranslationalSpeeds(double xSpeed, double ySpeed) {
    targetXSpeed = Optional.of(xSpeed);
    targetYSpeed = Optional.of(ySpeed);
  }

  // Either rotational speed or heading, depending on relativeTo mode (Radians)
  public void setRotation(Double rotation) {
    targetRotation = Optional.ofNullable(rotation);
  }
}
