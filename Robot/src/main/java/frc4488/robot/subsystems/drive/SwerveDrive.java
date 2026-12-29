package frc4488.robot.subsystems.drive;

import static edu.wpi.first.units.Units.Volts;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.config.ModuleConfig;
import com.pathplanner.lib.config.PIDConstants;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.estimator.SwerveDrivePoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.math.numbers.N1;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.math.numbers.N3;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StructPublisher;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.SPI;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.devices.Conductor;
import frc4488.lib.drive.SwerveModuleParameters;
import frc4488.lib.drive.SwerveModuleParameters.ModulePosition;
import frc4488.lib.hardwareio.SimGyroIO;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.logging.LogManager;
import frc4488.lib.math.RobotParameters;
import frc4488.lib.misc.Timed;
import frc4488.lib.misc.Util;
import frc4488.lib.misc.VectorUtil;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.sensors.gyro.GyroIO;
import frc4488.lib.sensors.gyro.navx.NavXGyroIO;
import frc4488.lib.sensors.gyro.pigeon.PigeonGyroIO;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.Robot;
import frc4488.robot.commands.drive.SwerveModifierCommand.SwerveModifier;
import frc4488.robot.constants.Constants;
import frc4488.robot.constants.Constants.DriveTrainConstants;
import frc4488.robot.constants.Constants2026;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.stream.Collectors;
import java.util.stream.Stream;
import org.littletonrobotics.junction.Logger;

/** Represents a swerve drive style drivetrain. */
public class SwerveDrive extends ShockwaveSubsystemBase {
  private static final double ZERO_PERIOD = 1;

  // Swerve modules are in the order: front left, front right, back left, back right
  private final Translation2d[] moduleLocations;
  private final SwerveModule[] swerveModules;
  private final Map<ModulePosition, SwerveModule> swerveModuleMap;
  private final Map<ModulePosition, Boolean> sStoppedModules;

  private final GyroIO gyro;
  private final Rotation2d gyroAdjustment;
  private final SwerveDriveKinematics kinematics;
  private final SwerveDrivePoseEstimator poseEstimator;

  public final SubsystemBase driveRequirement = childRequirement();
  public final SubsystemBase rotationRequirement = childRequirement();
  public final SubsystemBase modifierRequirement = childRequirement();
  public final SubsystemBase defaultPositionRequirement = childRequirement();

  private DriveRelativeTo relative = DriveRelativeTo.FIELD;
  private SwerveModifier modifier = SwerveModifier.forNone();
  private Optional<Double> overrideXSpeed = Optional.empty();
  private Optional<Double> overrideYSpeed = Optional.empty();
  private Optional<Double> overrideRotSpeed = Optional.empty();
  private boolean xPattern = false;
  private double lastZero;
  private ChassisSpeeds lastFieldRelativeChassisSpeeds = new ChassisSpeeds();
  private ChassisSpeeds fieldRelativeChassisAcceleration;

  private final SysIdRoutine driveRoutine;
  private SwerveModuleState[] curModuleStates =
      new SwerveModuleState[] {
        new SwerveModuleState(),
        new SwerveModuleState(),
        new SwerveModuleState(),
        new SwerveModuleState()
      };

  private Pose2d currentPose;
  private final Field2d field;
  private final StructPublisher<Pose2d> posePub;
  private double fieldPoseX;
  private double fieldPoseY;

  /**
   * The drive class for swerve robots
   *
   * @param gyro A NavX that's used to get the angle of the robot
   * @param modules Array of swerve modules in the order: front left, front right, back left, back
   *     right
   */
  public SwerveDrive(
      boolean pigeonGyro,
      PreferencesParser prefs,
      RobotParameters robotParams,
      Conductor conductor,
      LogManager logger) {

    SwerveModuleParameters[] swerveParameters =
        SwerveModuleParameters.getAllFromJson(prefs.getJsonObject("SwerveParameters"), robotParams);
    swerveModules = new SwerveModule[swerveParameters.length];
    for (int i = 0; i < swerveModules.length; i++) {
      int pos = swerveParameters[i].Position.ordinal();
      swerveModules[pos] =
          new SwerveModule(swerveParameters[i], robotParams, prefs, conductor, logger);
    }
    swerveModuleMap =
        Arrays.stream(swerveModules)
            .collect(
                Collectors.toUnmodifiableMap(SwerveModule::getRobotPosition, module -> module));
    moduleLocations =
        Stream.of(swerveModules).map(module -> module.getLocation()).toArray(Translation2d[]::new);
    kinematics = new SwerveDriveKinematics(moduleLocations);

    if (pigeonGyro) {
      gyro =
          PigeonGyroIO.createSimulatable(
              "Gyro",
              prefs.getInt("PigeonGyroCanID"),
              prefs.getString("PigeonGyroCanBus"),
              kinematics,
              getUntimedModulePositions());
    } else {
      gyro =
          NavXGyroIO.createSimulatable(
              "Gyro", SPI.Port.kMXP, kinematics, getUntimedModulePositions());
    }
    gyro.reset();
    gyroAdjustment = Rotation2d.fromDegrees(prefs.getDouble("GyroAdjustment"));

    poseEstimator =
        new SwerveDrivePoseEstimator(
            kinematics, gyroAdjustment, getUntimedModulePositions(), new Pose2d());
    currentPose = poseEstimator.getEstimatedPosition();

    field = new Field2d();
    posePub =
        NetworkTableInstance.getDefault()
            .getStructTopic("/SmartDashboard/RobotPose", Pose2d.struct)
            .publish();

    sStoppedModules = new HashMap<>();
    for (ModulePosition pos : ModulePosition.values()) {
      sStoppedModules.put(pos, false);
    }

    registerSStoppableIO(swerveModules);
    registerIO(gyro);

    if (!Arrays.stream(swerveModules).allMatch(SwerveModule::getFieldOrientedControlEnabled)) {
      Arrays.stream(swerveModules).forEach(module -> module.applyDrivePID(false, prefs));
    }

    driveRoutine =
        new SysIdRoutine(
            new SysIdRoutine.Config(
                null, null, null, (state) -> Logger.recordOutput("SysIdState", state.toString())),
            new SysIdRoutine.Mechanism(
                (volts) -> {
                  for (SwerveModule m : swerveModules) {
                    m.setDriveVoltage(volts.baseUnitMagnitude());
                    m.setSysIdAngle(Rotation2d.fromDegrees(0));
                  }
                  Logger.recordOutput(getName() + "/SysIDVoltage", volts.in(Volts));
                },
                null,
                driveRequirement));
  }

  public boolean isNear(Translation2d target, double maxPosDiff) {
    return currentPose.getTranslation().getDistance(target) < maxPosDiff;
  }

  public boolean isNear(Translation2d target, double maxPosDiff, double maxPosVel) {
    if (!isNear(target, maxPosDiff)) {
      return false;
    }
    ChassisSpeeds speeds = getRobotRelativeChassisSpeeds();
    double velocity =
        Math.sqrt(
            speeds.vxMetersPerSecond * speeds.vxMetersPerSecond
                + speeds.vyMetersPerSecond * speeds.vyMetersPerSecond);
    return velocity <= maxPosVel;
  }

  public boolean isNear(Rotation2d target, double maxAngleDiff) {
    return Math.abs(currentPose.getRotation().minus(target).getRadians()) < maxAngleDiff;
  }

  public boolean isNear(Rotation2d target, double maxAngleDiff, double maxAngleVel) {
    return isNear(target, maxAngleDiff)
        && getRobotRelativeChassisSpeeds().omegaRadiansPerSecond <= maxAngleVel;
  }

  public boolean isNear(Pose2d target, double maxPosDiff, double maxAngleDiff) {
    return isNear(target.getTranslation(), maxPosDiff)
        && isNear(target.getRotation(), maxAngleDiff);
  }

  public boolean isNear(
      Pose2d target, double maxPosDiff, double maxAngleDiff, double maxPosVel, double maxAngleVel) {
    return isNear(target.getTranslation(), maxPosDiff, maxPosVel)
        && isNear(target.getRotation(), maxAngleDiff, maxAngleVel);
  }

  public SwerveModule getModule(SwerveModuleParameters.ModulePosition pos) {
    for (SwerveModule module : swerveModules) {
      if (module.getRobotPosition() == pos) {
        return module;
      }
    }
    return null;
  }

  /**
   * @param xSpeed Speed of the robot in the x direction (forward) in m/s.
   * @param ySpeed Speed of the robot in the y direction (sideways) in m/s.
   * @param rot Angular rate of the robot in radians/sec.
   * @param fieldRelative Whether the provided x and y speeds are relative to the field.
   * @param centerOffset Offset from the robot center for point of rotation
   */
  public void assignModuleStates(
      double xSpeed, double ySpeed, double rot, DriveRelativeTo relative) {
    Rotation2d relativeRot =
        switch (relative) {
          case ROBOT -> null;
          case FIELD -> currentPose.getRotation();
          case GYRO -> gyro.getYaw();
        };

    rot *= modifier.rotationScale();

    Translation2d centerOffset = modifier.centerOffset();
    if (relativeRot != null) {
      centerOffset = centerOffset.rotateBy(relativeRot.unaryMinus());

      ChassisSpeeds speeds =
          ChassisSpeeds.fromFieldRelativeSpeeds(xSpeed, ySpeed, rot, relativeRot);
      xSpeed = speeds.vxMetersPerSecond;
      ySpeed = speeds.vyMetersPerSecond;
      rot = speeds.omegaRadiansPerSecond;
    }

    Vector<N2> speed = VecBuilder.fill(xSpeed, ySpeed);
    for (Vector<N2> scale : modifier.moveScale()) {
      Vector<N2> normalizedScale = scale.unit();
      Vector<N2> normalizedPerpendicularScale = VectorUtil.perpendicular(normalizedScale);
      double parallel = speed.dot(scale);
      double perpendicular = speed.dot(normalizedPerpendicularScale);
      speed =
          normalizedScale.times(parallel).plus(normalizedPerpendicularScale.times(perpendicular));
    }
    xSpeed = speed.get(0);
    ySpeed = speed.get(1);

    SwerveModuleState[] swerveModuleStates =
        kinematics.toSwerveModuleStates(new ChassisSpeeds(xSpeed, ySpeed, rot), centerOffset);
    assignModuleStates(swerveModuleStates);
  }

  public void assignModuleStates(Map<ModulePosition, SwerveModuleState> desiredStates) {
    assignModuleStates(
        Stream.of(swerveModules)
            .map(module -> desiredStates.get(module.getRobotPosition()))
            .toArray(SwerveModuleState[]::new));
  }

  public void assignModuleStates(ChassisSpeeds desiredStates, DriveRelativeTo relative) {
    assignModuleStates(
        desiredStates.vxMetersPerSecond,
        desiredStates.vyMetersPerSecond,
        desiredStates.omegaRadiansPerSecond,
        relative);
  }

  /**
   * Used to directly set the state of (and move) the swerve modules
   *
   * @param desiredStates A list of desired states for each of the swerve modules, following the
   *     order passed into {@link SwerveDriveKinematics}.
   */
  public void assignModuleStates(SwerveModuleState[] desiredStates) {
    SwerveDriveKinematics.desaturateWheelSpeeds(
        desiredStates,
        kinematics.toChassisSpeeds(desiredStates),
        DriveTrainConstants.SWERVE_DRIVE_MAX_SPEED,
        DriveTrainConstants.SWERVE_DRIVE_MAX_SPEED,
        DriveTrainConstants.SWERVE_ROTATION_MAX_SPEED);
    curModuleStates = desiredStates;
  }

  private void setModuleStates(SwerveModuleState[] states) {
    for (int i = 0; i < swerveModules.length; i++) {
      swerveModules[i].setDesiredState(states[i]);
    }
  }

  /**
   * @param xSpeed Speed of the robot in the x direction (forward) in m/s.
   * @param ySpeed Speed of the robot in the y direction (sideways) in m/s.
   * @param relative What to drive relative to
   */
  public void setTranslationSpeeds(double xSpeed, double ySpeed, DriveRelativeTo relative) {
    overrideXSpeed = Optional.of(xSpeed);
    overrideYSpeed = Optional.of(ySpeed);
    this.relative = relative;
  }

  /**
   * @param rotSpeed Angular rate of the robot in radians/sec.
   */
  public void setRotationSpeed(double rotSpeed) {
    overrideRotSpeed = Optional.of(rotSpeed);
  }

  public void setModifier(SwerveModifier modifier) {
    this.modifier = modifier;
  }

  public void clearModifier() {
    setModifier(SwerveModifier.forNone());
  }

  public SwerveModifier getModifier() {
    return modifier;
  }

  public DriveRelativeTo getRelative() {
    return relative;
  }

  public ChassisSpeeds getRobotRelativeChassisSpeeds() {
    SwerveModuleState[] moduleStates = new SwerveModuleState[swerveModules.length];
    for (int i = 0; i < swerveModules.length; i++) {
      moduleStates[i] = swerveModules[i].getCurrentState();
    }
    return kinematics.toChassisSpeeds(moduleStates);
  }

  public ChassisSpeeds getRelativeChassisSpeeds(DriveRelativeTo relative) {
    ChassisSpeeds chassisSpeeds = getRobotRelativeChassisSpeeds();
    if (relative == DriveRelativeTo.ROBOT) {
      return chassisSpeeds;
    }
    Translation2d fieldRelativeSpeeds =
        new Translation2d(chassisSpeeds.vxMetersPerSecond, chassisSpeeds.vyMetersPerSecond)
            .rotateBy(relative == DriveRelativeTo.GYRO ? gyro.getYaw() : currentPose.getRotation());
    return new ChassisSpeeds(
        fieldRelativeSpeeds.getX(),
        fieldRelativeSpeeds.getY(),
        chassisSpeeds.omegaRadiansPerSecond);
  }

  public ChassisSpeeds getFieldRelativeChassisAcceleration() {
    return fieldRelativeChassisAcceleration;
  }

  public void stop() {
    overrideXSpeed = Optional.of(0.);
    overrideYSpeed = Optional.of(0.);
    overrideRotSpeed = Optional.of(0.);
  }

  /** Updates the field relative position of the robot. */
  public void updateOdometry() {
    poseEstimator.updateWithTime(Timer.getTimestamp(), gyro.getYaw(), getUntimedModulePositions());
  }

  @Override
  public void zeroSensors() {
    for (SwerveModule module : swerveModules) {
      module.zeroSensors();
    }
    resetOdometry(poseEstimator.getEstimatedPosition(), true);
  }

  @Override
  public void updateSmartDashboard() {
    for (SwerveModule module : swerveModules) {
      module.updateSmartDashboard();
    }
    LeveledSmartDashboard.HIGH.putData("Field", field);
    posePub.set(currentPose);
    LeveledSmartDashboard.HIGH.putNumber("Gyro yaw", gyro.getYaw().getDegrees());
    LeveledSmartDashboard.INFO.putNumber("Gyro pitch", gyro.getPitch().getDegrees());
    LeveledSmartDashboard.INFO.putNumber("Gyro roll", gyro.getRoll().getDegrees());

    Logger.recordOutput("Drive/x", currentPose.getX());
    Logger.recordOutput("Drive/y", currentPose.getY());
    Logger.recordOutput("Drive/yaw", currentPose.getRotation());
    Logger.recordOutput("Robot_X_Coordinate", fieldPoseX);
    Logger.recordOutput("Robot_Y_Coordinate", fieldPoseY);
    Logger.recordOutput("Robot_Angle_(degrees)", gyro.getYaw().getDegrees());
  }

  /*
   * Keeping this here for now in case we need to sort logging files by data type
   *
   * <p>logger.makeLogFile("Swerve Module Desired Speeds", loggingFrequency) .withTrackable("Front
   * Left Desired Speed", m_frontLeft::getDesiredSpeed) .withTrackable("Front Right Desired
   * Speed", m_frontRight::getDesiredSpeed) .withTrackable("Back Left Desired Speed",
   * m_backLeft::getDesiredSpeed) .withTrackable("Back Right Desired Speed",
   * m_backRight::getDesiredSpeed);
   *
   * <p>logger.makeLogFile("Swerve Module Desired Angles", loggingFrequency) .withTrackable("Front
   * Left Desired Angle", m_frontLeft::getDesiredAngle) .withTrackable("Front Right Desired
   * Angle", m_frontRight::getDesiredAngle) .withTrackable("Back Left Desired Angle",
   * m_backLeft::getDesiredAngle) .withTrackable("Back Right Desired Angle",
   * m_backRight::getDesiredAngle);
   *
   * <p>logger.makeLogFile("Swerve Module Actual Speeds", loggingFrequency) .withTrackable("Front
   * Left Actual Speed", m_frontLeft::getSpeed) .withTrackable("Front RightActual Speed",
   * m_frontRight::getSpeed) .withTrackable("Back Left Actual Speed", m_backLeft::getSpeed)
   * .withTrackable("Back Right Actual Speed", m_backRight::getSpeed);
   *
   * <p>logger.makeLogFile("Swerve Module Actual Angles", loggingFrequency) .withTrackable("Front
   * Left Actual Angle", m_frontLeft::getAbsoluteAngleDegrees) .withTrackable("Front Right Actual
   * Angle", m_frontRight::getAbsoluteAngleDegrees) .withTrackable("Back Left Actual Angle",
   * m_backLeft::getAbsoluteAngleDegrees) .withTrackable("Back Right Actual Angle",
   * m_backRight::getAbsoluteAngleDegrees);
   */

  public SwerveDriveKinematics getKinematics() {
    return kinematics;
  }

  public Pose2d getOdometry() {
    return currentPose;
  }

  public Rotation2d getGyroYaw() {
    return gyro.getYaw();
  }

  public Rotation2d getGyroPitch() {
    return gyro.getPitch();
  }

  public Rotation2d getGyroRoll() {
    return gyro.getRoll();
  }

  public double getGyroYawVelocity() {
    return gyro.getYawVelocity();
  }

  public Rotation2d getGyroAdjustment() {
    return gyroAdjustment;
  }

  @SuppressWarnings("unchecked")
  private Timed<SwerveModulePosition>[] getModulePositions() {
    return (Timed<SwerveModulePosition>[])
        Stream.of(swerveModules).map(module -> module.getPosition()).toArray(Timed[]::new);
  }

  private Timed<SwerveModulePosition[]> getTimeCombinedModulePositions() {
    Timed<SwerveModulePosition>[] positions = getModulePositions();
    double time = 0;
    for (Timed<SwerveModulePosition> position : positions) {
      time += position.time();
    }
    time /= positions.length;
    for (Timed<SwerveModulePosition> position : positions) {
      double deltaTime = Math.abs(time - position.time());
      if (deltaTime > 0.1) {
        Robot.getConsole()
            .print("Motor position timestamp is very different from average: " + deltaTime + "s");
      }
    }

    return new Timed<>(
        time, Stream.of(positions).map(Timed::value).toArray(SwerveModulePosition[]::new));
  }

  private SwerveModulePosition[] getUntimedModulePositions() {
    return Stream.of(swerveModules)
        .map(module -> module.getPosition().value())
        .toArray(SwerveModulePosition[]::new);
  }

  public void consumeVisionEstimate(Pose2d visionMeasurement, double timestamp) {
    poseEstimator.addVisionMeasurement(visionMeasurement, timestamp);
  }

  public void consumeVisionEstimates(List<Timed<Pose2d>> visionMeasurements) {
    for (Timed<Pose2d> measurement : visionMeasurements) {
      poseEstimator.addVisionMeasurement(measurement.value(), measurement.time());
    }
  }

  public void consumeVisionEstimate(
      Pose2d visionMeasurement, double timestamp, Matrix<N3, N1> stdDeviation) {
    poseEstimator.addVisionMeasurement(visionMeasurement, timestamp, stdDeviation);
  }

  public void consumeVisionEstimates(
      List<Timed<Pose2d>> visionMeasurements, List<Matrix<N3, N1>> stdDeviation) {
    if (visionMeasurements.size() == stdDeviation.size()) {
      for (int i = 0; i < visionMeasurements.size(); i++) {
        Pose2d pose = visionMeasurements.get(i).value();
        if (pose.getMeasureY().magnitude() > 0
            && pose.getMeasureY().magnitude() < Constants2026.FieldConstants.FIELD_WIDTH
            && pose.getMeasureX().magnitude() > 0
            && pose.getMeasureX().magnitude() < Constants2026.FieldConstants.FIELD_LENGTH) {
          poseEstimator.addVisionMeasurement(
              new Pose2d(pose.getTranslation(), gyro.getYaw()),
              visionMeasurements.get(i).time(),
              stdDeviation.get(i));
        }
      }
    }
  }

  /**
   * @param target
   * @param threshold in radians
   * @return boolean
   */
  public boolean isYawStable(Rotation2d target, double threshold) {
    return Util.isInRangeWithThreshold(getGyroYaw().getRadians(), target.getRadians(), threshold);
  }

  @SuppressFBWarnings("EI_EXPOSE_REP")
  public Field2d getField() {
    return field;
  }

  public void toggleXPattern(boolean xPattern) {
    this.xPattern = xPattern;
  }

  @Override
  public void periodic() {
    if (RobotState.isDisabled() && Timer.getTimestamp() - lastZero > ZERO_PERIOD) {
      for (SwerveModule module : swerveModules) {
        module.zeroSensors();
      }
      lastZero = Timer.getTimestamp();
    }

    updateOdometry();
    currentPose = poseEstimator.getEstimatedPosition();
    field.setRobotPose(currentPose);
    fieldPoseX = currentPose.getX();
    fieldPoseY = currentPose.getY();

    checkAndAdjustSpeeds();

    Logger.recordOutput("xPatternEnabled", xPattern);

    if (xPattern) {
      assignModuleStates(
          Map.of(
              ModulePosition.FRONT_LEFT, new SwerveModuleState(0, new Rotation2d(Math.PI / 4)),
              ModulePosition.FRONT_RIGHT, new SwerveModuleState(0, new Rotation2d(-Math.PI / 4)),
              ModulePosition.BACK_LEFT, new SwerveModuleState(0, new Rotation2d(Math.PI * 3 / 4)),
              ModulePosition.BACK_RIGHT,
                  new SwerveModuleState(0, new Rotation2d(-Math.PI * 3 / 4))));
    }

    setModuleStates(curModuleStates);

    overrideXSpeed = Optional.empty();
    overrideYSpeed = Optional.empty();
    overrideRotSpeed = Optional.empty();

    fieldRelativeChassisAcceleration =
        getRelativeChassisSpeeds(DriveRelativeTo.FIELD)
            .minus(lastFieldRelativeChassisSpeeds)
            .div(Constants.ROBOT_LOOP_SECONDS);
    lastFieldRelativeChassisSpeeds = getRelativeChassisSpeeds(DriveRelativeTo.FIELD);

    Logger.recordOutput("robotPose", getOdometry());
  }

  @Override
  public void nonReplaySimulationPeriodic() {
    ((SimGyroIO) gyro).setNextModulePositions(getUntimedModulePositions());
  }

  public void checkAndAdjustSpeeds() {
    /*
    Note: Instead of all this, we could just convert the states in setModuleStates(SwerveModuleState[])
    to ChassisSpeeds, but that would cause an extra conversion to take place only to go right back
    to SwerveModuleStates. Inverse kinematics may not be a lossless conversion, so that method isn't
    ideal and we should limit performing inverse kinematics as much as possible.
    */
    List<Optional<Double>> presentForceSpeeds =
        List.of(overrideXSpeed, overrideYSpeed, overrideRotSpeed).stream()
            .filter(optionalSpeed -> optionalSpeed.isPresent())
            .toList();
    // All three speeds have been set, so we can ignore previous states
    if (presentForceSpeeds.size() == 3) {
      assignModuleStates(
          overrideXSpeed.get(), overrideYSpeed.get(), overrideRotSpeed.get(), relative);
      // Some of the speeds are the same, so perform forward kinematics to modify the previously
      // used ChassisSpeeds.
      // Don't change states anything if no speeds have been set this periodic loop
    } else if (!presentForceSpeeds.isEmpty()) {
      ChassisSpeeds prevSpeeds = getRelativeChassisSpeeds(relative);
      assignModuleStates(
          overrideXSpeed.orElse(prevSpeeds.vxMetersPerSecond).doubleValue(),
          overrideYSpeed.orElse(prevSpeeds.vyMetersPerSecond).doubleValue(),
          overrideRotSpeed.orElse(prevSpeeds.omegaRadiansPerSecond).doubleValue(),
          relative);
    }
  }

  public void configurePathPlanner(
      RobotParameters params, AutoPIDControllerContainer pid, boolean flipBasedOnAlliance) {
    AutoBuilder.configure(
        this::getOdometry,
        this::resetOdometry,
        this::getRobotRelativeChassisSpeeds,
        speeds -> assignModuleStates(speeds, DriveRelativeTo.ROBOT),
        new PPHolonomicDriveController(
            new PIDConstants(
                pid.xPidController.getP(), pid.xPidController.getI(), pid.xPidController.getD()),
            new PIDConstants(
                pid.thetaPidController.getP(),
                pid.thetaPidController.getI(),
                pid.thetaPidController.getD()),
            0.02),
        new RobotConfig(
            params.Mass,
            params.MomentOfInertia,
            new ModuleConfig(
                params.WheelRadius,
                Constants.DriveTrainConstants.SWERVE_DRIVE_MAX_SPEED,
                params.WheelCoefficientOfFriction,
                params.getWheelMotor(),
                params.WheelGearing,
                params.WheelCurrentLimit,
                params.WheelNumMotors),
            moduleLocations),
        flipBasedOnAlliance
            ? () ->
                DriverStation.getAlliance().map(alliance -> alliance == Alliance.Red).orElse(false)
            : () -> false,
        driveRequirement,
        rotationRequirement);
  }

  public void addSysIdWidgets(GroupWidget group, ProfiledPIDController thetaPidController) {
    final double initialRotPosition = swerveModules[0].getPosition().value().distanceMeters;
    Util.addSysIdWidgets(
        "Motors",
        group,
        driveRoutine,
        (command, reverse) ->
            new StartEndCommand(() -> {}, () -> {}, rotationRequirement)
                .alongWith(command)
                .until(
                    () ->
                        (Math.abs(
                                initialRotPosition
                                    - swerveModules[0].getPosition().value().distanceMeters)
                            > 3)));
  }

  /**
   * Sets your position on the field
   *
   * @param pose The position on the field you want the robot to think it's at
   * @param resetGyro If the gyro should have {@link GyroIO#reset()} called - note that {@link
   *     GyroIO#setYawOffset(Rotation2d)} is always called
   */
  public void resetOdometry(Pose2d pose, boolean resetGyro) {
    if (resetGyro) {
      gyro.reset();
      gyro.setYawOffset(pose.getRotation());
    } else {
      gyro.setYawOffset(pose.getRotation().minus(gyro.getYawRaw()));
    }
    poseEstimator.resetPosition(pose.getRotation(), getUntimedModulePositions(), pose);
  }

  /**
   * Sets your position on the field
   *
   * @param pose The position on the field you want the robot to think it's at
   */
  public void resetOdometry(Pose2d pose) {
    resetOdometry(pose, false);
  }

  @Override
  public void onSStop(boolean robotEnabled) {
    for (SwerveModule module : swerveModules) {
      if (!sStoppedModules.get(module.getRobotPosition())) {
        module.onSStop(robotEnabled);
      }
    }
  }

  @Override
  public void onSRestart(boolean robotEnabled) {
    for (SwerveModule module : swerveModules) {
      if (!sStoppedModules.get(module.getRobotPosition())) {
        module.onSRestart(robotEnabled);
      }
    }
  }

  public void setSStopped(ModulePosition pos, boolean sStopped) {
    boolean prevSStopped = sStoppedModules.put(pos, sStopped);
    if (prevSStopped != sStopped && !isSStopped()) {
      SwerveModule module = swerveModuleMap.get(pos);
      if (sStopped) {
        module.onSStop(RobotState.isEnabled());
      } else {
        module.onSRestart(RobotState.isEnabled());
      }
    }
  }

  public boolean isSpecificallySStopped(ModulePosition pos) {
    return sStoppedModules.get(pos);
  }
}
