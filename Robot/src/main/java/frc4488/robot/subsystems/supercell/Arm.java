package frc4488.robot.subsystems.supercell;

import edu.wpi.first.math.controller.ArmFeedforward;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import frc4488.lib.devices.motors.rev.REVMotor;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.logging.LogManager;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.sensors.DigitalSensor;
import frc4488.lib.sensors.absoluteencoder.MagneticEncoder;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.commands.supercell.arm.MoveArmWithPID;
import frc4488.robot.commands.supercell.arm.MoveArmWithPID.AnglePIDSetpoint;
import frc4488.robot.constants.Constants2023.RobotConstants.ArmConstants;
import frc4488.robot.constants.Constants2023.RobotConstants.ArmConstants.ArmSetpoint;
import java.util.Collections;
import java.util.HashMap;
import java.util.Map;
import java.util.Optional;
import java.util.function.Consumer;
import org.littletonrobotics.junction.Logger;

public class Arm extends ShockwaveSubsystemBase {

  private static final double DEFAULT_OFFSET = 0.2915;
  private static final double IN_THRESHOLD = -1.71;
  private static final double ARM_HOLD_VOLTAGE = -0.5;
  protected final ProfiledPIDController pidController;
  private final REVMotor rightArmMotor; // master
  private final REVMotor leftArmMotor; // follower
  private final ArmFeedforward armFeedForward;
  private final MagneticEncoder encoder;
  private double desiredAngle;
  private boolean encoderFlip;
  private double upKp;
  private double upKi;
  private double upKd;
  private double downKp;
  private double downKi;
  private double downKd;
  private double pickUpKp;
  private double pickUpKi;
  private double pickUpKd;
  private double inKp;
  private boolean onDashboard;
  private boolean hasHallEffects;
  private AnglePIDSetpoint armMinimumSetpoint;
  private double encoderOffset;
  private double armOffset = 0;
  private double feedForwardKs;
  private double feedForwardKg;
  private double feedForwardKv;
  private double feedForwardKa;
  private final Optional<DigitalSensor> upperHallEffect;
  private final Optional<DigitalSensor> lowerHallEffect;
  private int lowerHallEffectPort;
  private int upperHallEffectPort;

  public final Map<ArmSetpoint, AnglePIDSetpoint> armSetpoints;

  public Arm(PreferencesParser prefs, LogManager logger) {
    updateFromPrefs(prefs);

    rightArmMotor =
        REVMotor.create("Right Arm", prefs.getInt("RightArmMotorID"), false, true, false);
    leftArmMotor = REVMotor.create("Left Arm", prefs.getInt("LeftArmMotorID"), false, true, false);

    rightArmMotor.batchConfig(
        () -> {
          rightArmMotor.configStatorCurrentLimit(ArmConstants.ARM_CURRENT_LIMIT);
          rightArmMotor.configInverted(!encoderFlip);
        });

    leftArmMotor.batchConfig(
        () -> {
          leftArmMotor.configStatorCurrentLimit(ArmConstants.ARM_CURRENT_LIMIT);
          leftArmMotor.configFollow(rightArmMotor, true);
        });

    registerMotors(rightArmMotor, leftArmMotor);

    encoder = new MagneticEncoder(4, 2048, 0, !encoderFlip, 1025);

    armFeedForward = new ArmFeedforward(feedForwardKs, feedForwardKg, feedForwardKv, feedForwardKa);
    if (hasHallEffects) {
      lowerHallEffect = Optional.of(new DigitalSensor(lowerHallEffectPort, true));
      upperHallEffect = Optional.of(new DigitalSensor(upperHallEffectPort, true));
    } else {
      lowerHallEffect = Optional.empty();
      upperHallEffect = Optional.empty();
    }
    onDashboard = LeveledSmartDashboard.INFO.isEnabled();
    LeveledSmartDashboard.addChangeListener(
        (prev, now) -> {
          boolean nowOnDashboard = LeveledSmartDashboard.INFO.isEnabled();
          if (!onDashboard && nowOnDashboard) {
            putToDashboard();
          } else if (onDashboard && !nowOnDashboard) {
            readFromDashboard();
          }
          onDashboard = nowOnDashboard;
        });
    if (onDashboard) {
      putToDashboard();
    }
    pidController =
        new ProfiledPIDController(upKp, upKi, upKd, new TrapezoidProfile.Constraints(3, 3));

    final Map<ArmSetpoint, AnglePIDSetpoint> armSetpointsMap = new HashMap<>();
    putSetpointInMap(armSetpointsMap, ArmSetpoint.LOW_SCORE, downKp, downKi, downKd);
    putSetpointInMap(armSetpointsMap, ArmSetpoint.MID_SCORE, upKp, upKi, upKd);
    putSetpointInMap(armSetpointsMap, ArmSetpoint.HIGH_SCORE, upKp, upKi, upKd);
    putSetpointInMap(armSetpointsMap, ArmSetpoint.SUBSTATION, upKp, upKi, upKd);
    putSetpointInMap(armSetpointsMap, ArmSetpoint.PIECE_PICKUP, pickUpKp, pickUpKi, pickUpKd);
    putSetpointInMap(armSetpointsMap, ArmSetpoint.DEFAULT_MINIMUM, downKp, downKi, downKd);
    armSetpoints = Collections.unmodifiableMap(armSetpointsMap);

    CommandScheduler.getInstance()
        .schedule(
            new MoveArmWithPID(this, getMinimumSetpoint())
                .ignoringDisable(true)
                .withName("StowArm"));
  }

  private void putSetpointInMap(
      Map<ArmSetpoint, AnglePIDSetpoint> map, ArmSetpoint setpoint, double p, double i, double d) {
    map.put(setpoint, new AnglePIDSetpoint(new Rotation2d(setpoint.angleRadians), p, i, d));
  }

  private void updateFromPrefs(PreferencesParser prefs) {
    upKp = prefs.tryGetValue(prefs::getDouble, "UpArmP", 0.0);
    upKi = prefs.tryGetValue(prefs::getDouble, "UpArmI", 0.0);
    upKd = prefs.tryGetValue(prefs::getDouble, "UpArmD", 0.0);
    downKp = prefs.tryGetValue(prefs::getDouble, "DownArmP", 0.0);
    downKi = prefs.tryGetValue(prefs::getDouble, "DownArmI", 0.0);
    downKd = prefs.tryGetValue(prefs::getDouble, "DownArmD", 0.0);
    pickUpKp = prefs.tryGetValue(prefs::getDouble, "PickUpArmP", 0.0);
    pickUpKi = prefs.tryGetValue(prefs::getDouble, "PickUpArmI", 0.0);
    pickUpKd = prefs.tryGetValue(prefs::getDouble, "PickUpArmD", 0.0);
    inKp = prefs.tryGetValue(prefs::getDouble, "InArmP", 0.0);
    encoderFlip = prefs.tryGetValue(prefs::getBoolean, "ArmEncoderFlipped", false);
    hasHallEffects = prefs.tryGetValue(prefs::getBoolean, "HasHallEffects", false);
    if (hasHallEffects) {
      upperHallEffectPort = prefs.tryGetValue(prefs::getInt, "UpperHallEffectPort", 6);
      lowerHallEffectPort = prefs.tryGetValue(prefs::getInt, "LowerHallEffectPort", 5);
    }
    feedForwardKs = prefs.tryGetValue(prefs::getDouble, "ArmKs", 1.5);
    feedForwardKg = prefs.tryGetValue(prefs::getDouble, "ArmKg", 0.04);
    feedForwardKv = prefs.tryGetValue(prefs::getDouble, "ArmKv", 3.0);
    feedForwardKa = prefs.tryGetValue(prefs::getDouble, "ArmKa", 0.0);
    armMinimumSetpoint =
        new AnglePIDSetpoint(
            new Rotation2d(
                prefs.tryGetValue(
                    prefs::getDouble, "ArmMinimumValue", ArmSetpoint.DEFAULT_MINIMUM.angleRadians)),
            downKp,
            downKi,
            downKd);
    encoderOffset = prefs.tryGetValue(prefs::getDouble, "ArmEncoderOffset", DEFAULT_OFFSET);
  }

  public void putToDashboard() {
    SmartDashboard.putNumber("UpP", upKp);
    SmartDashboard.putNumber("UpI", upKi);
    SmartDashboard.putNumber("UpD", upKd);
    SmartDashboard.putNumber("DownP", downKp);
    SmartDashboard.putNumber("DownI", downKi);
    SmartDashboard.putNumber("DownD", downKd);
    SmartDashboard.putNumber("PickUpP", pickUpKp);
    SmartDashboard.putNumber("PickUpI", pickUpKi);
    SmartDashboard.putNumber("PickUpD", pickUpKd);
    SmartDashboard.putNumber("In P", inKp);
  }

  public void readFromDashboard() {
    upKp = SmartDashboard.getNumber("UpP", upKp);
    upKi = SmartDashboard.getNumber("UpI", upKi);
    upKd = SmartDashboard.getNumber("UpD", upKd);
    downKp = SmartDashboard.getNumber("DownP", downKp);
    downKi = SmartDashboard.getNumber("DownI", downKi);
    downKd = SmartDashboard.getNumber("DownD", downKd);
    pickUpKp = SmartDashboard.getNumber("PickUpP", pickUpKp);
    pickUpKi = SmartDashboard.getNumber("PickUpI", pickUpKi);
    pickUpKd = SmartDashboard.getNumber("PickUpD", pickUpKd);
    inKp = SmartDashboard.getNumber("In P", inKp);
  }

  public AnglePIDSetpoint getMinimumSetpoint() {
    return armMinimumSetpoint;
  }

  @Override
  public void onStart() {
    super.onStart();
    pidController.reset(getMeasurement());
  }

  public void modifyPIDController(Consumer<ProfiledPIDController> modifier) {
    modifier.accept(pidController);
  }

  public void setArmPosition(double goalAngle) {
    desiredAngle = goalAngle;
    goalAngle += armOffset;
    goalAngle = Math.max(goalAngle, armMinimumSetpoint.getAngle());
    goalAngle = Math.min(goalAngle, ArmConstants.ARM_MAXIMUM_VALUE);
    pidController.reset(getMeasurement());
    pidController.setGoal(goalAngle);
  }

  public void raiseOffset() {
    armOffset += ArmConstants.ARM_CHANGE;
    setArmPosition(desiredAngle);
  }

  public void lowerOffset() {
    armOffset -= ArmConstants.ARM_CHANGE;
    setArmPosition(desiredAngle);
  }

  public double getMeasurement() {
    return (encoder.getAngleRaw() - encoderOffset) * (encoderFlip ? -1 : 1);
  }

  private void setMotorVoltage() {
    if (((lowerHallEffect.isPresent() && lowerHallEffect.get().get())
            || (upperHallEffect.isPresent() && upperHallEffect.get().get()))
        && desiredAngle <= armMinimumSetpoint.getAngle()) {
      rightArmMotor.setVoltage(ARM_HOLD_VOLTAGE);
    } else {
      double pidVolts = pidController.calculate(getMeasurement());
      double feedforwardVolts =
          armFeedForward.calculate(
              pidController.getSetpoint().position, pidController.getSetpoint().velocity);
      double volts = feedforwardVolts + pidVolts;
      rightArmMotor.setVoltage(volts);

      LeveledSmartDashboard.INFO.putNumber("Applied arm voltage", volts);
      LeveledSmartDashboard.INFO.putNumber("Applied feedforward voltage", feedforwardVolts);
    }
  }

  @Override
  public void periodic() {
    if (onDashboard) {
      readFromDashboard();
    }

    if (getMeasurement() <= IN_THRESHOLD && desiredAngle <= IN_THRESHOLD) {
      pidController.setPID(inKp, downKi, downKd);
    }

    setMotorVoltage();
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void updateSmartDashboard() {
    LeveledSmartDashboard.INFO.putNumber("Arm Encoder Angle With Offset", getMeasurement());
    LeveledSmartDashboard.INFO.putNumber("Arm Encoder Angle Raw", encoder.getAngleRaw());

    LeveledSmartDashboard.INFO.putNumber("Desired Encoder Angle", desiredAngle);
    LeveledSmartDashboard.INFO.putNumber(
        "Arm Position SetPoint", pidController.getSetpoint().position);
    LeveledSmartDashboard.INFO.putNumber(
        "Arm Velocity SetPoint", pidController.getSetpoint().velocity);
    LeveledSmartDashboard.INFO.putBoolean("Encoder flip", encoderFlip);
    LeveledSmartDashboard.INFO.putData("Arm PID controller", pidController);
    if (upperHallEffect.isPresent()) {
      LeveledSmartDashboard.INFO.putBoolean("Upper Hall Effect", upperHallEffect.get().get());
    }
    if (lowerHallEffect.isPresent()) {
      LeveledSmartDashboard.INFO.putBoolean("Lower Hall Effect", lowerHallEffect.get().get());
    }
    LeveledSmartDashboard.INFO.putNumber(
        "Arm Motor Current", rightArmMotor.getStatorCurrent() + leftArmMotor.getStatorCurrent());
    Logger.recordOutput("Encoder Angle", getMeasurement());
    Logger.recordOutput("Desired_Encoder_Angle", desiredAngle);
    Logger.recordOutput("Position Setpoint", pidController.getSetpoint().position);
    Logger.recordOutput("Velocity Setpoint", pidController.getSetpoint().velocity);
  }

  @Override
  public void onSRestart(boolean robotEnabled) {
    super.onSRestart(robotEnabled);
    if (robotEnabled) {
      pidController.reset(getMeasurement());
    }
  }
}
