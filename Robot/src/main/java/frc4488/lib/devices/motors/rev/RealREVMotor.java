package frc4488.lib.devices.motors.rev;

import com.ctre.phoenix6.signals.GravityTypeValue;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.LimitSwitchConfig;
import com.revrobotics.spark.config.LimitSwitchConfig.Behavior;
import com.revrobotics.spark.config.LimitSwitchConfig.Type;
import com.revrobotics.spark.config.MAXMotionConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import frc4488.lib.devices.motors.HardLimitType;
import frc4488.lib.devices.motors.Motor;
import frc4488.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;

public class RealREVMotor extends REVMotor {

  private final SparkMax motor;
  private final SparkMaxConfig config;
  private double gearRatio;
  private double linearRadius;
  private boolean useAbsoluteEncoder;

  RealREVMotor(
      String name,
      int motorID,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake) {
    super(name, disabledBrake, enabledBrake, sStoppedBrake);
    this.motor = new SparkMax(motorID, MotorType.kBrushless);
    this.config = new SparkMaxConfig();
    this.gearRatio = 1;
    this.linearRadius = 1 / Constants.TAU;
    applyNeutralMode(disabledBrake);
  }

  @Override
  public boolean configMaxMotion(double maxVelocity, double maxAcceleration) {
    MAXMotionConfig config = new MAXMotionConfig();
    config.cruiseVelocity(maxVelocity);
    config.maxAcceleration(maxAcceleration);
    this.config.closedLoop.apply(config);
    useMaxMotion = true;
    return applyConfig();
  }

  @Override
  protected boolean applyConfigInternal() {
    return delayConfig
        || motor.configure(config, ResetMode.kResetSafeParameters, PersistMode.kNoPersistParameters)
            == REVLibError.kOk;
  }

  @Override
  protected boolean applyFollow() {
    return true;
  }

  @Override
  public boolean configFollow(Motor parent, boolean inverted) {
    if (parent instanceof RealREVMotor parentRev) {
      config.follow(parentRev.motor, inverted);
    } else {
      config.disableFollowerMode();
    }
    return applyConfig();
  }

  @Override
  public boolean configInverted(boolean inverted) {
    config.inverted(inverted);
    return applyConfig();
  }

  @Override
  public boolean configGearRatio(double gearRatio) {
    this.gearRatio = gearRatio;
    config.encoder.positionConversionFactor(gearRatio / (linearRadius * Constants.TAU));
    return applyConfig();
  }

  @Override
  public boolean configLinearRadius(double linearRadius) {
    this.linearRadius = linearRadius;
    config.encoder.positionConversionFactor(gearRatio / (linearRadius * Constants.TAU));
    return applyConfig();
  }

  @SuppressFBWarnings("NS_DANGEROUS_NON_SHORT_CIRCUIT")
  @Override
  protected boolean configZero(double zero, double currentPosition) {
    boolean internalEncoderSet =
        (motor.getEncoder().setPosition(currentPosition) == REVLibError.kOk);
    if (useAbsoluteEncoder) {
      config.absoluteEncoder.zeroOffset((zero % 1 + 1) % 1);
    } else {
      motor.getEncoder().setPosition(zero);
    }
    return internalEncoderSet & applyConfig();
  }

  @Override
  public boolean configUseAbsoluteEncoder(boolean useAbsoluteEncoder) {
    this.useAbsoluteEncoder = useAbsoluteEncoder;
    config.closedLoop.feedbackSensor(
        useAbsoluteEncoder ? FeedbackSensor.kAbsoluteEncoder : FeedbackSensor.kPrimaryEncoder);
    return applyConfig();
  }

  @Override
  public boolean configInvertedAbsoluteEncoder(boolean inverted) {
    config.absoluteEncoder.inverted(inverted);
    return applyConfig();
  }

  private ClosedLoopSlot getREVSlot(int slot) {
    return switch (slot) {
      case 0 -> ClosedLoopSlot.kSlot0;
      case 1 -> ClosedLoopSlot.kSlot1;
      case 2 -> ClosedLoopSlot.kSlot2;
      case 3 -> ClosedLoopSlot.kSlot3;
      default -> throw new IllegalArgumentException("Only slots 0-3 supported!");
    };
  }

  @Override
  public boolean configPID(double p, double i, double d, int slot) {
    config.closedLoop.pid(p, i, d, getREVSlot(slot));
    return applyConfig();
  }

  @Override
  public boolean configIZone(double iZone, int slot) {
    config.closedLoop.iZone(iZone, getREVSlot(slot));
    return applyConfig();
  }

  @Override
  public boolean configPIDWrapping(double min, double max) {
    config.closedLoop.positionWrappingEnabled(true);
    config.closedLoop.positionWrappingInputRange(min, max);
    return applyConfig();
  }

  @Override
  public boolean configFeedforward(
      double s, double v, double a, double g, GravityTypeValue gravityType, int slot) {
    config.closedLoop.feedForward.kS(s, getREVSlot(slot));
    config.closedLoop.feedForward.kV(v, getREVSlot(slot));
    config.closedLoop.feedForward.kA(a, getREVSlot(slot));
    if (gravityType == GravityTypeValue.Elevator_Static) {
      config.closedLoop.feedForward.kG(g, getREVSlot(slot));
    } else {
      config.closedLoop.feedForward.kCos(g, getREVSlot(slot));
    }
    return applyConfig();
  }

  @Override
  public boolean configVoltageCompensation(double nominalVoltage) {
    config.voltageCompensation(nominalVoltage);
    return applyConfig();
  }

  @Override
  public boolean configStatorCurrentLimit(double idealLimit, double backupLimit) {
    config.smartCurrentLimit((int) Math.floor(idealLimit));
    config.secondaryCurrentLimit(backupLimit);
    return applyConfig();
  }

  @Override
  public boolean configSoftLimits(double min, double max) {
    config.softLimit.reverseSoftLimitEnabled(true);
    config.softLimit.reverseSoftLimit(min);
    config.softLimit.forwardSoftLimitEnabled(true);
    config.softLimit.forwardSoftLimit(max);
    return applyConfig();
  }

  @Override
  public boolean enableSoftLimits(boolean enabled) {
    config.softLimit.reverseSoftLimitEnabled(enabled);
    config.softLimit.forwardSoftLimitEnabled(enabled);
    return applyConfig();
  }

  @Override
  public boolean configHardLimits(HardLimitType min, HardLimitType max) {
    config.limitSwitch.reverseLimitSwitchTriggerBehavior(
        (min != HardLimitType.DISABLED) ? Behavior.kStopMovingMotor : Behavior.kKeepMovingMotor);
    config.limitSwitch.reverseLimitSwitchType(
        min == HardLimitType.NORMALLY_CLOSED
            ? LimitSwitchConfig.Type.kNormallyClosed
            : Type.kNormallyOpen);
    config.limitSwitch.forwardLimitSwitchTriggerBehavior(
        (max != HardLimitType.DISABLED) ? Behavior.kStopMovingMotor : Behavior.kKeepMovingMotor);
    config.limitSwitch.forwardLimitSwitchType(
        max == HardLimitType.NORMALLY_CLOSED
            ? LimitSwitchConfig.Type.kNormallyClosed
            : Type.kNormallyOpen);
    return applyConfig();
  }

  @Override
  protected void setPercentInternal(double percent) {
    motor.set(percent);
  }

  @Override
  protected void setVoltageInternal(double voltage) {
    motor.setVoltage(voltage);
  }

  @Override
  protected void setTargetPositionInternal(
      double position, double velocity, double feedforward, int slot) {
    motor
        .getClosedLoopController()
        .setSetpoint(
            position,
            (useMaxMotion) ? ControlType.kMAXMotionPositionControl : ControlType.kPosition,
            getREVSlot(slot),
            feedforward);
  }

  @Override
  protected void setTargetVelocityInternal(
      double velocity, double acceleration, double feedforward, int slot) {
    motor
        .getClosedLoopController()
        .setSetpoint(
            velocity * 60,
            (useMaxMotion) ? ControlType.kMAXMotionVelocityControl : ControlType.kVelocity,
            getREVSlot(slot),
            feedforward);
  }

  @Override
  protected void setNeutralModeInternal(boolean brake) {
    config.idleMode(brake ? IdleMode.kBrake : IdleMode.kCoast);
    applyConfig();
  }

  @Override
  protected void applyNeutralModeInternal() {
    motor.set(0);
  }

  @Override
  public void updateInputs() {
    inputs.position =
        useAbsoluteEncoder
            ? motor.getAbsoluteEncoder().getPosition()
            : motor.getEncoder().getPosition();
    inputs.velocity =
        useAbsoluteEncoder
            ? motor.getAbsoluteEncoder().getVelocity()
            : motor.getEncoder().getVelocity();
    inputs.statorCurrent = motor.getOutputCurrent();
    inputs.forwardLimitSwitch = motor.getForwardLimitSwitch().isPressed();
    inputs.reverseLimitSwitch = motor.getReverseLimitSwitch().isPressed();

    Logger.recordOutput(name + "/setpoint", motor.getClosedLoopController().getSetpoint());
    Logger.recordOutput(
        name + "/setpointPosition", motor.getClosedLoopController().getMAXMotionSetpointPosition());
    Logger.recordOutput(
        name + "/setpointVelocity", motor.getClosedLoopController().getMAXMotionSetpointVelocity());

    Logger.processInputs(getName(), inputs);
  }
}
