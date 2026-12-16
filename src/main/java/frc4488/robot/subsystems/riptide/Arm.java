package frc4488.robot.subsystems.riptide;

import com.ctre.phoenix6.signals.GravityTypeValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.GenericPublisher;
import edu.wpi.first.networktables.NetworkTableType;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj.smartdashboard.Mechanism2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismLigament2d;
import edu.wpi.first.wpilibj.smartdashboard.MechanismRoot2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj.util.Color;
import edu.wpi.first.wpilibj.util.Color8Bit;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc4488.lib.commands.CommandUtil;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.devices.motors.Motor;
import frc4488.lib.devices.motors.SimMotor;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.hardwareio.AbsoluteEncoderIO;
import frc4488.lib.hardwareio.DigitalSensorIO;
import frc4488.lib.math.EpsilonUtil;
import frc4488.lib.misc.Util;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.constants.Constants;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefHeight;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefSide;
import frc4488.robot.subsystems.leds.RaspberryPiLEDController;
import java.util.Optional;
import org.littletonrobotics.junction.Logger;

public class Arm extends ShockwaveSubsystemBase {
  /* Length from end of extension to wheel at the end of the manipulator */
  private static final double MANIPULATOR_LENGTH = 0.125;
  private static final double PIVOT_TO_LEGAL_LENGTH = 1.00584;
  private static final double PIVOT_OFFSET = 0.08255;

  /** Mass of the extension and manipulator combined (kg) */
  private static final double ARM_MASS = 10.175;

  /**
   * Radius of the thing that moves the extension pulley (for converting between force and torque)
   * (m)
   */
  private static final double EXTENSION_PULLEY_RADIUS = 0.04;

  /** The length of the extension when the motor is at 0 (m) */
  private static final double EXTENSION_MINIMUM_LENGTH = 0.854075;

  /**
   * The length of the extension when fully extended, used to interpolate the moment of inertia and
   * gravity in simulation (m)
   *
   * <p><strong>This should NOT be used as the maximum extension of an actual robot
   */
  private static final double EXTENSION_MAXIMUM_LENGTH_FOR_SIMULATION = 1.6220703125;

  /**
   * Distance between the center of rotation of the arm and the center of the extension,
   * perpendicular to the extension (m)
   */
  private static final double SHOULDER_RADIUS = 0.086932;

  /** Max torque that friction will apply to the shoulder motor when not moving (Nm) */
  private static final double SHOULDER_STATIC_FRICTION = 6.5;

  /** Max torque that friction will apply to the shoulder motor when moving (Nm) */
  private static final double SHOULDER_DYNAMIC_FRICTION = 6.5;

  /** Max torque that friction will apply to the extension motor when not moving (Nm) */
  private static final double EXTENSION_STATIC_FRICTION = 0;

  /** Max torque that friction will apply to the extension motor when moving (Nm) */
  private static final double EXTENSION_DYNAMIC_FRICTION = 0;

  /** The lowest angle the arm is allowed to attempt to move down */
  private static final Rotation2d SHOULDER_MINIMUM_ANGLE = Rotation2d.fromRotations(0.00244140625);

  /** The highest angle the arm is allowed to attempt to move up */
  private static final Rotation2d SHOULDER_MAXIMUM_ANGLE = Rotation2d.fromRotations(0.250);

  /** The moment of inertia when the extension is completely retracted (kgm^2) */
  private static final double MINIMUM_MOMENT_OF_INERTIA = 2.703;

  /** The moment of inertia when the extension is completely extended (kgm^2) */
  private static final double MAXIMUM_MOMENT_OF_INERTIA = 9.074;

  /**
   * Distance from the axis of rotation to the center of mass when the extension is completely
   * retracted (m)
   */
  private static final double MINIMUM_CENTER_OF_MASS = 0.394;

  /**
   * Distance from the axis of rotation to the center of mass when the extension is completely
   * extended (m)
   */
  private static final double MAXIMUM_CENTER_OF_MASS = 0.695;

  private static final double SHOULDER_STATOR_CURRENT_LIMIT = 40;
  private static final double EXTENSION_STATOR_CURRENT_LIMIT = 50;

  private static final double MECHANISM_2D_WIDTH = 6;

  private static final Rotation2d SHOULDER_STABLE_RANGE = Rotation2d.fromDegrees(2);
  private static final Rotation2d SHOULDER_NEAR_RANGE = Rotation2d.fromDegrees(35);
  private static final Rotation2d ANTI_CLIMB_SHOULDER_ANGLE = Rotation2d.fromRotations(0.23);
  private static final Rotation2d LATCH_RELEASED_POSITION = Rotation2d.fromRotations(0.2);

  private static final double EXTENSION_STABLE_RANGE = 0.01;
  private static final double EXTENSION_NEAR_RANGE = 0.5;
  private static final double ANTI_CLIMB_MAXIMUM_RETRACTION = 0.1;

  private static final double SHOULDER_GEAR_BOX_REDUCTION = 103.6;
  private static final double EXTENSION_GEAR_BOX_REDUCTION = 6.923076923;

  private static final double BUMPER_EXTENSION_LIMIT = Units.inchesToMeters(18) - 0.09;

  private static final double CLIMB_SERVO_DISENGAGED = 0.5;
  private static final double CLIMB_SERVO_ENGAGED = 1;

  public enum Position {
    FLOOR(SHOULDER_MINIMUM_ANGLE, 0.0, false),
    HP_INTAKE(Rotation2d.fromRotations(0.128), 0.0, false),
    CORAL_L1(Rotation2d.fromRotations(0.060), 0.0, false),
    CORAL_L2(Rotation2d.fromRotations(0.093), 0.0, false),
    CORAL_L3(Rotation2d.fromRotations(0.240), 1.22, true),
    CORAL_L4(Rotation2d.fromRotations(0.228), 1.766, true),
    ALGAE_L2(Rotation2d.fromRotations(0.111), 0, false),
    ALGAE_L3(Rotation2d.fromRotations(0.150), 1.129, false),
    PROCESSOR(Rotation2d.fromRotations(0.033), 0, false),
    CLIMB_UP(Rotation2d.fromRotations(0.220), 0.0, false),
    CLIMB_DOWN(Rotation2d.fromRotations(0.084), -1, false);

    public static Position fromReefCoral(ReefHeight level) {
      return switch (level) {
        case L1 -> CORAL_L1;
        case L2 -> CORAL_L2;
        case L3 -> CORAL_L3;
        case L4 -> CORAL_L4;
      };
    }

    public static Position fromReefAlgae(ReefSide side) {
      return side.isAlgaeL3() ? ALGAE_L3 : ALGAE_L2;
    }

    private static void clampAll(double maxExtension) {
      for (Position pos : values()) {
        pos.clamp(maxExtension);
      }
    }

    private final Rotation2d unclampedAngle;
    private final double unclampedExtension;
    private final boolean maxExtension;
    private final boolean onBack;

    private boolean clamped;
    private Rotation2d angle;
    private double extension;

    private Position(Rotation2d angle, double extension, boolean onBack) {
      this.unclampedAngle = angle;
      this.unclampedExtension = extension;
      this.maxExtension = EpsilonUtil.epsilonEquals(extension, -1);
      this.onBack = onBack;
    }

    private void clamp(double maxExtension) {
      clamped = true;
      angle =
          Rotation2d.fromRadians(
              MathUtil.clamp(
                  unclampedAngle.getRadians(),
                  SHOULDER_MINIMUM_ANGLE.getRadians(),
                  SHOULDER_MAXIMUM_ANGLE.getRadians()));
      extension = MathUtil.clamp(unclampedExtension, EXTENSION_MINIMUM_LENGTH, maxExtension);
    }

    private void checkClamped() {
      if (!clamped) {
        throw new IllegalStateException("clamp(...) hasn't been called yet!");
      }
    }

    public Rotation2d getAngle() {
      checkClamped();
      return angle;
    }

    public double getExtension(double currentMaxExtension) {
      checkClamped();
      return maxExtension ? currentMaxExtension : extension;
    }

    public boolean isOnBack() {
      return onBack;
    }
  }

  private final TalonFXMotor shoulderMotor;
  private final TalonFXMotor[] shoulderMotors;
  private final AbsoluteEncoderIO shoulderEncoder;
  private final DigitalSensorIO shoulderHallEffect;

  private final TalonFXMotor extensionMotor;
  private final TalonFXMotor[] extensionMotors;
  private final DigitalSensorIO extensionHallEffect;

  private final DigitalSensorIO leftInductiveSensor;
  private final DigitalSensorIO rightInductiveSensor;
  private final Optional<DigitalSensorIO> latchSensor;
  private boolean latchReleased;

  private final Optional<Servo> climbServo;

  private final double maxExtension;

  private boolean shoulderSStopped;
  private boolean extensionSStopped;

  private double extensionZero;
  private boolean isInZeroingMode;
  private boolean isExtensionZeroed;
  private final Alert extensionNotZeroedAlert;

  private Position targetPosition = Position.HP_INTAKE;
  private double shoulderAdjustment;
  private double extensionAdjustment;
  private boolean allowExitBumpers;

  private final SysIdRoutine shoulderSysId;
  private final SysIdRoutine extensionSysId;

  private final GenericPublisher ledShoulderPercent;
  private final GenericPublisher ledShoulderClimbingPercent;
  private final GenericPublisher ledExtensionPercent;

  private final Mechanism2d armMech = new Mechanism2d(MECHANISM_2D_WIDTH, 4);
  private final MechanismRoot2d armRoot =
      armMech.getRoot("arm", -0.219065 + MECHANISM_2D_WIDTH / 2, 0.174498);
  private final MechanismLigament2d targetPivot =
      armRoot.append(
          new MechanismLigament2d(
              "targetPivot", Units.inchesToMeters(3.25), 0, 10, new Color8Bit(Color.kWhite)));
  private final MechanismLigament2d targetShoulder =
      targetPivot.append(
          new MechanismLigament2d(
              "targetShoulder", Units.inchesToMeters(26), -90, 10, new Color8Bit(Color.kGreen)));
  private final MechanismLigament2d targetExtension =
      targetShoulder.append(
          new MechanismLigament2d("targetExtension", 0, 0, 5, new Color8Bit(Color.kCyan)));

  private final MechanismLigament2d currentPivot =
      armRoot.append(
          new MechanismLigament2d(
              "currentPivot", Units.inchesToMeters(3.25), 0, 10, new Color8Bit(Color.kMagenta)));
  private final MechanismLigament2d currentShoulder =
      currentPivot.append(
          new MechanismLigament2d(
              "currentShoulder", Units.inchesToMeters(26), -90, 10, new Color8Bit(Color.kYellow)));
  private final MechanismLigament2d currentExtension =
      currentShoulder.append(
          new MechanismLigament2d("currentExtension", 0, 0, 5, new Color8Bit(Color.kRed)));

  public Arm(PreferencesParser prefs) {
    armRoot.append(
        new MechanismLigament2d(
            "maxLength", Units.inchesToMeters(39.6), 0, 1, new Color8Bit(Color.kPurple)));
    targetExtension.append(
        new MechanismLigament2d(
            "targetManipulator", MANIPULATOR_LENGTH, -70, 10, new Color8Bit(Color.kBlue)));
    currentExtension.append(
        new MechanismLigament2d(
            "currentManipulator", MANIPULATOR_LENGTH, -70, 10, new Color8Bit(Color.kDarkOrange)));

    maxExtension = prefs.getDouble("ExtensionMax");
    Position.clampAll(maxExtension);

    shoulderMotor =
        TalonFXMotor.createSimulatable(
            "arm/shoulder",
            prefs.getInt("ShoulderID1"),
            true,
            true,
            true,
            DCMotor.getKrakenX60(1),
            1,
            0,
            SHOULDER_STATIC_FRICTION,
            SHOULDER_DYNAMIC_FRICTION,
            false,
            false);
    TalonFXMotor shoulderFollower1 =
        TalonFXMotor.create("arm/shoulderFollower1", prefs.getInt("ShoulderID2"), true, true, true);
    TalonFXMotor shoulderFollower2 =
        TalonFXMotor.create("arm/shoulderFollower2", prefs.getInt("ShoulderID3"), true, true, true);
    TalonFXMotor shoulderFollower3 =
        TalonFXMotor.create("arm/shoulderFollower3", prefs.getInt("ShoulderID4"), true, true, true);
    shoulderFollower1.configFollow(shoulderMotor, false);
    shoulderFollower2.configFollow(shoulderMotor, true);
    shoulderFollower3.configFollow(shoulderMotor, true);
    shoulderMotors =
        new TalonFXMotor[] {shoulderMotor, shoulderFollower1, shoulderFollower2, shoulderFollower3};

    extensionMotor =
        TalonFXMotor.createSimulatable(
            "arm/extension",
            prefs.getInt("ExtensionID1"),
            true,
            true,
            true,
            DCMotor.getFalcon500(1),
            ARM_MASS * EXTENSION_PULLEY_RADIUS * EXTENSION_PULLEY_RADIUS / 2,
            0,
            EXTENSION_STATIC_FRICTION,
            EXTENSION_DYNAMIC_FRICTION,
            false,
            false);
    TalonFXMotor extensionFollower =
        TalonFXMotor.create(
            "arm/extensionFollower", prefs.getInt("ExtensionID2"), true, true, true);
    extensionFollower.configFollow(extensionMotor, false);
    extensionMotors = new TalonFXMotor[] {extensionMotor, extensionFollower};

    shoulderMotor.batchConfig(
        () -> {
          double p = prefs.getDouble("ShoulderP");
          double i = prefs.getDouble("ShoulderI");
          double d = prefs.getDouble("ShoulderD");
          double s = prefs.getDouble("ShoulderS");
          double v = prefs.getDouble("ShoulderV");
          double a = prefs.getDouble("ShoulderA");
          double g = prefs.getDouble("ShoulderG");
          double slot1Scalar = prefs.getDouble("ShoulderSlot1Scalar");
          shoulderMotor.configPID(p, i, d, 0);
          shoulderMotor.configPID(p * slot1Scalar, i * slot1Scalar, d * slot1Scalar, 1);
          shoulderMotor.configPID(100, 0, 0, 2);
          shoulderMotor.configFeedforward(s, v, a, g, GravityTypeValue.Arm_Cosine, 0);
          shoulderMotor.configFeedforward(
              s, v * slot1Scalar, a * slot1Scalar, g * slot1Scalar, GravityTypeValue.Arm_Cosine, 1);
          shoulderMotor.configFeedforward(0.4326, 10, 2.4196, 0, GravityTypeValue.Arm_Cosine, 2);
          shoulderMotor.configMotionMagic(
              prefs.getDouble("ShoulderMaxV"), prefs.getDouble("ShoulderMaxA"), 0);
          shoulderMotor.configSoftLimits(
              SHOULDER_MINIMUM_ANGLE.getRotations(), SHOULDER_MAXIMUM_ANGLE.getRotations());
        });

    for (TalonFXMotor motor : shoulderMotors) {
      motor.batchConfig(
          () -> {
            motor.configInverted(true);
            motor.configGearRatio(SHOULDER_GEAR_BOX_REDUCTION);
            motor.configStatorCurrentLimit(SHOULDER_STATOR_CURRENT_LIMIT);
          });
    }

    extensionMotor.batchConfig(
        () -> {
          extensionMotor.configPID(
              prefs.getDouble("ExtensionP"),
              prefs.getDouble("ExtensionI"),
              prefs.getDouble("ExtensionD"));
          extensionMotor.configFeedforward(
              prefs.getDouble("ExtensionS"),
              prefs.getDouble("ExtensionV"),
              prefs.getDouble("ExtensionA"));
          extensionMotor.configMotionMagic(
              prefs.getDouble("ExtensionMaxV"), prefs.getDouble("ExtensionMaxA"), 0);
          extensionMotor.configSoftLimits(EXTENSION_MINIMUM_LENGTH, maxExtension + 1);
        });

    for (TalonFXMotor motor : extensionMotors) {
      motor.batchConfig(
          () -> {
            motor.configStatorCurrentLimit(EXTENSION_STATOR_CURRENT_LIMIT);
            motor.configGearRatio(EXTENSION_GEAR_BOX_REDUCTION);
            motor.configLinearRadius(EXTENSION_PULLEY_RADIUS);
          });
    }

    shoulderHallEffect =
        DigitalSensorIO.createHallEffectSensor(
            prefs.getInt("ShoulderHallEffectPort"), "arm/shoulderHallEffect");

    extensionHallEffect =
        DigitalSensorIO.createHallEffectSensor(
            prefs.getInt("ExtensionHallEffectPort"), "arm/extensionHallEffect");

    shoulderEncoder =
        AbsoluteEncoderIO.createCan(
            prefs.getInt("ShoulderEncoderPort"),
            "rio",
            prefs.getDouble("ShoulderEncoderOffset"),
            prefs.getBoolean("ShoulderEncoderInverted"),
            "arm/shoulderEncoder");

    int latchSensorId = prefs.getInt("LatchSensor");
    latchSensor =
        latchSensorId == -1
            ? Optional.empty()
            : Optional.of(DigitalSensorIO.create(latchSensorId, false, "arm/latchSensor"));
    leftInductiveSensor =
        DigitalSensorIO.create(prefs.getInt("LeftClimbSensorID"), false, "arm/leftClimbSensor");
    rightInductiveSensor =
        DigitalSensorIO.create(prefs.getInt("RightClimbSensorID"), false, "arm/rightClimbSensor");

    int climbServoId = prefs.getInt("ClimbServo");
    climbServo = climbServoId == -1 ? Optional.empty() : Optional.of(new Servo(climbServoId));

    registerMotors(
        shoulderMotor,
        extensionMotor,
        shoulderFollower1,
        shoulderFollower2,
        shoulderFollower3,
        extensionFollower);
    registerIO(shoulderHallEffect, extensionHallEffect, shoulderEncoder);
    latchSensor.ifPresent(this::registerIO);

    extensionNotZeroedAlert = new Alert("Extension is not zeroed", AlertType.kWarning);

    SmartDashboard.putData("ArmState", armMech);
    setDefaultCommand(moveTo(Arm.Position.HP_INTAKE));

    shoulderSysId = shoulderMotor.createSysId(this);
    extensionSysId = extensionMotor.createSysId(this);

    ledShoulderPercent =
        RaspberryPiLEDController.TABLE
            .getTopic(RiptideLEDModes.TableKeys.SHOULDER_PERCENT)
            .genericPublish(NetworkTableType.kDouble.getValueStr());
    ledShoulderClimbingPercent =
        RaspberryPiLEDController.TABLE
            .getTopic(RiptideLEDModes.TableKeys.SHOULDER_CLIMBING_PERCENT)
            .genericPublish(NetworkTableType.kDouble.getValueStr());
    ledExtensionPercent =
        RaspberryPiLEDController.TABLE
            .getTopic(RiptideLEDModes.TableKeys.EXTENSION_PERCENT)
            .genericPublish(NetworkTableType.kDouble.getValueStr());
  }

  private double getExtensionPosition() {
    if (!isExtensionZeroed) {
      return EXTENSION_MINIMUM_LENGTH;
    }
    return extensionMotor.getPosition() - extensionZero;
  }

  private void setExtensionTargetPosition(double position) {
    extensionMotor.setTargetPosition(position + extensionZero);
  }

  public final boolean isExtensionSStopped() {
    return extensionSStopped;
  }

  public final boolean isShoulderSStopped() {
    return shoulderSStopped;
  }

  public void setShoulderSStopped(boolean sStopped) {
    if (shoulderSStopped != sStopped && !isSStopped()) {
      if (sStopped) {
        for (Motor motor : shoulderMotors) {
          motor.onSStop(RobotState.isEnabled());
        }
      } else {
        for (Motor motor : shoulderMotors) {
          motor.onSRestart(RobotState.isEnabled());
        }
      }
    }
    shoulderSStopped = sStopped;
  }

  public void setExtensionSStopped(boolean sStopped) {
    if (extensionSStopped != sStopped && !isSStopped()) {
      if (sStopped) {
        for (Motor motor : extensionMotors) {
          motor.onSStop(RobotState.isEnabled());
        }
      } else {
        for (Motor motor : extensionMotors) {
          motor.onSRestart(RobotState.isEnabled());
        }
      }
    }
    extensionSStopped = sStopped;
  }

  @Override
  public void onSStop(boolean robotEnabled) {
    if (!shoulderSStopped) {
      for (Motor motor : shoulderMotors) {
        motor.onSStop(robotEnabled);
      }
    }
    if (!extensionSStopped) {
      for (Motor motor : extensionMotors) {
        motor.onSStop(robotEnabled);
      }
    }
  }

  @Override
  public void onSRestart(boolean robotEnabled) {
    if (!shoulderSStopped) {
      for (Motor motor : shoulderMotors) {
        motor.onSRestart(robotEnabled);
      }
    }
    if (!extensionSStopped) {
      for (Motor motor : extensionMotors) {
        motor.onSRestart(robotEnabled);
      }
    }
  }

  public Position getTargetArmPosition() {
    return targetPosition;
  }

  public Command moveTo(Position pos, boolean allowExitBumpers) {
    return CommandUtil.indefiniteInstantCommand(
            () -> {
              this.targetPosition = pos;
              this.allowExitBumpers = allowExitBumpers;
            },
            this)
        .withName("Arm Position [" + pos + "]");
  }

  public Command moveTo(Position pos) {
    return moveTo(pos, true);
  }

  public Command adjustShoulder(double adjustment) {
    return new InstantCommand(() -> shoulderAdjustment += adjustment)
        .withName("Adjust Shoulder [" + adjustment + "]");
  }

  public Command adjustExtension(double adjustment) {
    return new InstantCommand(() -> extensionAdjustment += adjustment)
        .withName("Adjust Extension [" + adjustment + "]");
  }

  public Command adjustShoulderRepeatedly(double speed) {
    return adjustShoulder(speed)
        .repeatedly()
        .withName("Adjust Shoulder Repeatedly [" + speed + "]");
  }

  public Command adjustExtensionRepeatedly(double speed) {
    return adjustExtension(speed)
        .repeatedly()
        .withName("Adjust Extension Repeatedly [" + speed + "]");
  }

  public Double getAdjustedTargetAngle() {
    if (targetPosition == null) {
      return null;
    }
    return MathUtil.clamp(
        targetPosition.getAngle().getRotations() + shoulderAdjustment,
        SHOULDER_MINIMUM_ANGLE.getRotations(),
        SHOULDER_MAXIMUM_ANGLE.getRotations());
  }

  public Double getAdjustedTargetExtension() {
    if (targetPosition == null) {
      return null;
    }
    return MathUtil.clamp(
        targetPosition.getExtension(calcMaxExtension(targetPosition.getAngle()))
            + extensionAdjustment,
        EXTENSION_MINIMUM_LENGTH,
        maxExtension);
  }

  public boolean isAtTarget() {
    return isShoulderAtTarget() && isExtensionAtTarget();
  }

  public boolean isNearTarget() {
    return isShoulderNearTarget() && isExtensionNearTarget();
  }

  public boolean isShoulderAtTarget() {
    if (shoulderSStopped || targetPosition == null) {
      return true;
    }
    return Util.isInRangeWithThreshold(
        shoulderMotor.getPosition(),
        getAdjustedTargetAngle(),
        SHOULDER_STABLE_RANGE.getRotations());
  }

  public boolean isShoulderNearTarget() {
    if (shoulderSStopped || targetPosition == null) {
      return true;
    }
    return Util.isInRangeWithThreshold(
        shoulderMotor.getPosition(), getAdjustedTargetAngle(), SHOULDER_NEAR_RANGE.getRotations());
  }

  public boolean isExtensionAtTarget() {
    if (extensionSStopped || targetPosition == null) {
      return true;
    }
    return EpsilonUtil.epsilonEquals(getAdjustedTargetExtension(), EXTENSION_MINIMUM_LENGTH)
        ? getExtensionPosition() - getAdjustedTargetExtension() < EXTENSION_STABLE_RANGE
        : Util.isInRangeWithThreshold(
            getExtensionPosition(), getAdjustedTargetExtension(), EXTENSION_STABLE_RANGE);
  }

  public boolean isExtensionNearTarget() {
    if (extensionSStopped || targetPosition == null) {
      return true;
    }
    return EpsilonUtil.epsilonEquals(getAdjustedTargetExtension(), EXTENSION_MINIMUM_LENGTH)
        ? getExtensionPosition() - getAdjustedTargetExtension() < EXTENSION_NEAR_RANGE
        : Util.isInRangeWithThreshold(
            getExtensionPosition(), getAdjustedTargetExtension(), EXTENSION_NEAR_RANGE);
  }

  private boolean getLeftInductiveSensor() {
    return !leftInductiveSensor.get();
  }

  private boolean getRightInductiveSensor() {
    return !rightInductiveSensor.get();
  }

  public boolean isEngaged() {
    return getLeftInductiveSensor() && getRightInductiveSensor();
  }

  public void setIsInZeroingMode(boolean isInZeroingMode) {
    if (isInZeroingMode) {
      isExtensionZeroed = false;
    }
    this.isInZeroingMode = isInZeroingMode;
  }

  public boolean getExtensionHallEffect() {
    return extensionHallEffect.get();
  }

  public double getExtensionMotorStatorCurrent() {
    return extensionMotor.getStatorCurrent();
  }

  public void zeroExtension() {
    extensionMotor.configRelativeZero(EXTENSION_MINIMUM_LENGTH);
    isExtensionZeroed = true;
    extensionZero = 0;
  }

  public boolean getIsExtensionZeroed() {
    return isExtensionZeroed;
  }

  private void disabledZeroExtension() {
    if (!isExtensionZeroed && extensionHallEffect.get()) {
      zeroExtension();
    }
  }

  private double getMaxExtensionPadding(Rotation2d armAngle) {
    // Maps rotations on the interval 0.1-0.2 to padding on the interval 0.01-0.05
    double padding =
        frc4488.lib.math.MathUtil.mapClamped(armAngle.getRotations(), 0.1, 0.2, 0.01, 0.05);
    if (!allowExitBumpers) {
      padding += BUMPER_EXTENSION_LIMIT;
    }
    return padding;
  }

  private double calcMaxExtension(Rotation2d currentAngle) {
    if (currentAngle.getCos() < 0) {
      return Double.MAX_VALUE;
    }
    double currentMaxExtension =
        (PIVOT_TO_LEGAL_LENGTH
                    - getMaxExtensionPadding(currentAngle)
                    + PIVOT_OFFSET * Math.sin(currentAngle.getRadians()))
                / Math.cos(currentAngle.getRadians())
            - MANIPULATOR_LENGTH;
    return MathUtil.clamp(currentMaxExtension, EXTENSION_MINIMUM_LENGTH, maxExtension);
  }

  private double calcLowestLegalShoulder(Rotation2d targetAngle, double extension) {
    double calc =
        (PIVOT_TO_LEGAL_LENGTH
                - getMaxExtensionPadding(targetAngle)
                + PIVOT_OFFSET * Math.sin(targetAngle.getRadians()))
            / (extension + MANIPULATOR_LENGTH);
    if (calc > 1) {
      return SHOULDER_MINIMUM_ANGLE.getRotations();
    }
    return Rotation2d.fromRadians(Math.acos(calc)).getRotations();
  }

  public void addShoulderSysIdWidgets(GroupWidget group) {
    Util.addSysIdWidgets(
        "Shoulder",
        group,
        shoulderSysId,
        (command, reverse) ->
            command.until(
                () ->
                    reverse
                        ? shoulderMotor.getPosition() <= SHOULDER_MINIMUM_ANGLE.getRotations()
                            || shoulderHallEffect.get()
                        : shoulderMotor.getPosition() >= SHOULDER_MAXIMUM_ANGLE.getRotations()));
  }

  public void addExtensionSysIdWidgets(GroupWidget group) {
    Util.addSysIdWidgets(
        "Extension",
        group,
        extensionSysId,
        (command, reverse) ->
            command.until(
                () ->
                    reverse
                        ? getExtensionPosition() <= EXTENSION_MINIMUM_LENGTH
                        : getExtensionPosition() >= maxExtension));
  }

  @Override
  public void onStart() {
    super.onStart();
  }

  @Override
  public void onStop() {
    super.onStop();
  }

  @Override
  public void zeroSensors() {
    double currentPosition = shoulderEncoder.getAngle() / Constants.TAU;
    if (currentPosition > 0.5) {
      // Make currentPosition range from -0.5 to 0.5 rotations instead of 0 to 1
      currentPosition--;
    }
    for (Motor motor : shoulderMotors) {
      motor.configRelativeZero(currentPosition);
    }
  }

  @Override
  public void updateSmartDashboard() {
    extensionNotZeroedAlert.set(!isExtensionZeroed && !extensionSStopped && !isSStopped());

    Logger.recordOutput("arm/target angle", targetPosition == null ? 0 : getAdjustedTargetAngle());
    Logger.recordOutput(
        "arm/target extension", targetPosition == null ? 0 : getAdjustedTargetExtension());
    Logger.recordOutput("arm/extension zero", extensionZero);

    Logger.recordOutput("arm/angle converged", isShoulderAtTarget());
    Logger.recordOutput("arm/angle near", isShoulderNearTarget());
    Logger.recordOutput("arm/extension converged", isExtensionAtTarget());
    Logger.recordOutput("arm/extension near", isExtensionNearTarget());

    ledShoulderPercent.setDouble(
        RaspberryPiLEDController.getSubsystemPercent(
            shoulderMotor.getPosition(),
            targetPosition == null ? 0 : getAdjustedTargetAngle(),
            SHOULDER_MINIMUM_ANGLE.getRotations(),
            SHOULDER_MAXIMUM_ANGLE.getRotations()));
    ledShoulderClimbingPercent.setDouble(
        RaspberryPiLEDController.getSubsystemPercent(
            shoulderMotor.getPosition(),
            targetPosition == null ? 0 : getAdjustedTargetAngle(),
            Position.CLIMB_DOWN.getAngle().getRotations(),
            Position.CLIMB_UP.getAngle().getRotations()));
    ledExtensionPercent.setDouble(
        RaspberryPiLEDController.getSubsystemPercent(
            extensionMotor.getPosition(),
            targetPosition == null ? 0 : getAdjustedTargetExtension(),
            EXTENSION_MINIMUM_LENGTH,
            maxExtension));
  }

  @Override
  public void periodic() {
    if (extensionHallEffect.get()) {
      shoulderAdjustment = 0;
      extensionAdjustment = 0;
    }

    currentShoulder.setAngle(shoulderMotor.getPosition() * 360);
    currentExtension.setLength(getExtensionPosition() - EXTENSION_MINIMUM_LENGTH);

    if (latchSensor.isPresent()) {
      if (RobotState.isDisabled()) {
        latchReleased = false;
      } else if (!latchSensor.get().get()
          || shoulderMotor.getPosition() > LATCH_RELEASED_POSITION.getRotations()) {
        latchReleased = true;
      }
      if (!latchReleased) {
        if (RobotState.isDisabled()) {
          shoulderMotor.applyNeutralMode();
        } else {
          shoulderMotor.setPercent(0.05);
        }
        extensionMotor.applyNeutralMode();
        climbServo.ifPresent(servo -> servo.set(CLIMB_SERVO_DISENGAGED));
        targetShoulder.setAngle(180);
        targetExtension.setLength(currentExtension.getLength());
        return;
      }
    }

    if (targetPosition == null) {
      shoulderMotor.applyNeutralMode();
      extensionMotor.applyNeutralMode();
      targetShoulder.setAngle(currentShoulder.getAngle());
      targetExtension.setLength(currentExtension.getLength());
      return;
    }

    int shoulderPID =
        (getExtensionPosition() > (EXTENSION_MINIMUM_LENGTH + maxExtension) / 2 ? 1 : 0);
    boolean climbDownSlot = targetPosition == Position.CLIMB_DOWN;

    double targetAngle =
        Math.max(
            getAdjustedTargetAngle(),
            calcLowestLegalShoulder(
                Rotation2d.fromRotations(getAdjustedTargetAngle()), getExtensionPosition()));

    if (isInZeroingMode) {
      extensionMotor.setPercent(-0.05);
      targetAngle = shoulderMotor.getPosition();
      climbDownSlot = false;
    } else if (isExtensionZeroed) {
      if (shoulderMotor.getPosition() > ANTI_CLIMB_SHOULDER_ANGLE.getRotations()
          && getAdjustedTargetExtension()
              < getExtensionPosition() - ANTI_CLIMB_MAXIMUM_RETRACTION) {
        extensionMotor.applyNeutralMode();
      } else if (isShoulderNearTarget()) {
        setExtensionTargetPosition(getAdjustedTargetExtension());
      } else {
        setExtensionTargetPosition(EXTENSION_MINIMUM_LENGTH);
      }
    } else {
      extensionMotor.applyNeutralMode();
    }

    if (climbDownSlot) {
      if (shoulderMotor.getPosition() < Arm.Position.CLIMB_DOWN.getAngle().getRotations()) {
        shoulderMotor.applyNeutralMode();
      } else {
        shoulderMotor.setVoltage(-3.5);
      }
    } else if (shoulderHallEffect.get()
        && EpsilonUtil.epsilonEquals(
            targetPosition.getAngle().getRotations(), SHOULDER_MINIMUM_ANGLE.getRotations())) {
      shoulderMotor.applyNeutralMode();
    } else {
      shoulderMotor.setTargetPosition(targetAngle + shoulderAdjustment, shoulderPID);
    }

    if (climbServo.isPresent()) {
      climbServo.get().set(climbDownSlot ? CLIMB_SERVO_ENGAGED : CLIMB_SERVO_DISENGAGED);
    }

    targetShoulder.setAngle(Units.radiansToDegrees(targetAngle * Constants.TAU));
    targetExtension.setLength(getAdjustedTargetExtension() - EXTENSION_MINIMUM_LENGTH);
  }

  @Override
  public void nonReplaySimulationPeriodic() {
    SimMotor shoulderSim = (SimMotor) shoulderMotor;
    SimMotor extensionSim = (SimMotor) extensionMotor;

    if (shoulderSim.getPosition() < SHOULDER_MINIMUM_ANGLE.getRotations()) {
      shoulderSim.setPosition(SHOULDER_MINIMUM_ANGLE.getRotations());
      shoulderSim.setVelocity(0);
    }

    if (shoulderSim.getPosition() > SHOULDER_MAXIMUM_ANGLE.getRotations()) {
      shoulderSim.setPosition(SHOULDER_MAXIMUM_ANGLE.getRotations());
      shoulderSim.setVelocity(0);
    }

    if (extensionSim.getPosition() < EXTENSION_MINIMUM_LENGTH) {
      extensionSim.setPosition(EXTENSION_MINIMUM_LENGTH);
      extensionSim.setVelocity(0);
    }

    if (extensionSim.getPosition() > maxExtension) {
      extensionSim.setPosition(maxExtension);
      extensionSim.setVelocity(0);
    }

    double extensionLen = extensionSim.getPosition();

    double centrifugalForce =
        ARM_MASS * Math.pow(shoulderSim.getVelocity() * Constants.TAU, 2) * extensionLen / 2;

    shoulderSim.setMomentOfInertia(getCurrentMomentOfInertia() / 4); // 4 motors
    shoulderSim.setExternalTorque(getCurrentGravityTorque() - centrifugalForce * SHOULDER_RADIUS);

    extensionSim.setExternalForce(centrifugalForce);
  }

  @Override
  public void disabledPeriodic() {
    disabledZeroExtension();
  }

  public double getCurrentMomentOfInertia() {
    return frc4488.lib.math.MathUtil.map(
        extensionMotor.getPosition(),
        EXTENSION_MINIMUM_LENGTH,
        EXTENSION_MAXIMUM_LENGTH_FOR_SIMULATION,
        MINIMUM_MOMENT_OF_INERTIA,
        MAXIMUM_MOMENT_OF_INERTIA);
  }

  public double getCurrentCenterOfMass() {
    return frc4488.lib.math.MathUtil.map(
        extensionMotor.getPosition(),
        EXTENSION_MINIMUM_LENGTH,
        EXTENSION_MAXIMUM_LENGTH_FOR_SIMULATION,
        MINIMUM_CENTER_OF_MASS,
        MAXIMUM_CENTER_OF_MASS);
  }

  public double getCurrentGravityTorque() {
    return getCurrentCenterOfMass()
        * ARM_MASS
        * Math.cos(shoulderMotor.getPosition() * Constants.TAU)
        * Constants.GRAVITY;
  }
}
