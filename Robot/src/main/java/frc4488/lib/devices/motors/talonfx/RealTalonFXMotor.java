package frc4488.lib.devices.motors.talonfx;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.controls.DutyCycleOut;
import com.ctre.phoenix6.controls.Follower;
import com.ctre.phoenix6.controls.MotionMagicVelocityVoltage;
import com.ctre.phoenix6.controls.MotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionTorqueCurrentFOC;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VelocityTorqueCurrentFOC;
import com.ctre.phoenix6.controls.VelocityVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.ForwardLimitTypeValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.MotorAlignmentValue;
import com.ctre.phoenix6.signals.NeutralModeValue;
import com.ctre.phoenix6.signals.ReverseLimitTypeValue;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import edu.wpi.first.wpilibj.Timer;
import frc4488.lib.devices.motors.HardLimitType;
import frc4488.lib.devices.motors.Motor;
import frc4488.robot.constants.Constants;
import java.util.Set;
import org.littletonrobotics.junction.Logger;

public class RealTalonFXMotor extends TalonFXMotor {

  private final TalonFX motor;
  private final TalonFXConfiguration config;

  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<AngularVelocity> velocitySignal;
  private final StatusSignal<Current> supplyCurrentSignal;
  private final StatusSignal<Current> statorCurrentSignal;
  private final StatusSignal<Current> torqueCurrentSignal;
  private final StatusSignal<Voltage> supplyVoltageSignal;
  private final StatusSignal<Voltage> torqueVoltageSignal;
  private final Set<StatusSignal<?>> signals;

  private final Follower followControl;
  private final DutyCycleOut percentControl;
  private final VoltageOut voltageControl;
  private final PositionVoltage positionControl;
  private final MotionMagicVoltage magicPositionControl;
  private final VelocityVoltage velocityControl;
  private final MotionMagicVelocityVoltage magicVelocityControl;
  private final VelocityTorqueCurrentFOC velocityTorqueCurrentControl;
  private final PositionTorqueCurrentFOC positionTorqueCurrentControl;
  private final NeutralOut neutralControl;

  private int followId;
  private MotorAlignmentValue followAlignment;
  private double gearRatio;
  private double linearRadius;
  private boolean motionMagic;
  private boolean enableFieldOrientedControl;

  RealTalonFXMotor(
      String name,
      int motorID,
      String canbus,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake) {
    super(name, disabledBrake, enabledBrake, sStoppedBrake);

    this.motor = new TalonFX(motorID, new CANBus(canbus));
    this.config = new TalonFXConfiguration();

    this.positionSignal = motor.getPosition();
    this.velocitySignal = motor.getVelocity();
    this.supplyCurrentSignal = motor.getSupplyCurrent();
    this.statorCurrentSignal = motor.getStatorCurrent();
    this.torqueCurrentSignal = motor.getTorqueCurrent();
    this.supplyVoltageSignal = motor.getSupplyVoltage();
    this.torqueVoltageSignal = motor.getMotorVoltage();
    this.signals =
        Set.of(
            positionSignal,
            velocitySignal,
            supplyCurrentSignal,
            statorCurrentSignal,
            torqueCurrentSignal,
            supplyVoltageSignal,
            torqueVoltageSignal);

    this.followControl = new Follower(0, MotorAlignmentValue.Aligned);
    this.percentControl = new DutyCycleOut(0);
    this.voltageControl = new VoltageOut(0);
    this.positionControl = new PositionVoltage(0);
    this.magicPositionControl = new MotionMagicVoltage(0);
    this.velocityControl = new VelocityVoltage(0);
    this.magicVelocityControl = new MotionMagicVelocityVoltage(0);
    this.positionTorqueCurrentControl = new PositionTorqueCurrentFOC(0);
    this.velocityTorqueCurrentControl = new VelocityTorqueCurrentFOC(0);
    this.neutralControl = new NeutralOut();

    this.followId = -1;
    this.gearRatio = 1;
    this.linearRadius = 1 / Constants.TAU;

    applyNeutralMode(disabledBrake);
  }

  @Override
  protected boolean applyConfigInternal() {
    return delayConfig || motor.getConfigurator().apply(config).isOK();
  }

  @Override
  protected boolean applyFollow() {
    return followId == -1
        || motor
            .setControl(followControl.withLeaderID(followId).withMotorAlignment(followAlignment))
            .isOK();
  }

  @Override
  public boolean configFollow(Motor parent, boolean inverted) {
    if (parent instanceof RealTalonFXMotor parentTalon) {
      followId = parentTalon.motor.getDeviceID();
      followAlignment = inverted ? MotorAlignmentValue.Opposed : MotorAlignmentValue.Aligned;
      if (!isSStopped()) {
        return motor
            .setControl(followControl.withLeaderID(followId).withMotorAlignment(followAlignment))
            .isOK();
      }
      return true;
    } else {
      followId = -1;
      applyNeutralMode();
      return true;
    }
  }

  @Override
  public boolean configInverted(boolean inverted) {
    config.MotorOutput.Inverted =
        (inverted ? InvertedValue.Clockwise_Positive : InvertedValue.CounterClockwise_Positive);
    return applyConfig();
  }

  @Override
  public boolean configGearRatio(double gearRatio) {
    this.gearRatio = gearRatio;
    config.Feedback.SensorToMechanismRatio = gearRatio / (linearRadius * Constants.TAU);
    return applyConfig();
  }

  @Override
  public boolean configLinearRadius(double linearRadius) {
    this.linearRadius = linearRadius;
    config.Feedback.SensorToMechanismRatio = gearRatio / (linearRadius * Constants.TAU);
    return applyConfig();
  }

  @Override
  protected boolean configZero(double zero, double currentPosition) {
    return motor.setPosition(currentPosition).isOK();
  }

  @Override
  public boolean configEncoderSource(
      FeedbackSensorSourceValue source, int id, double rotorOffset, double rotorToSensorRatio) {
    config.Feedback.FeedbackSensorSource = source;
    config.Feedback.FeedbackRemoteSensorID = id;
    config.Feedback.FeedbackRotorOffset = rotorOffset;
    config.Feedback.RotorToSensorRatio = rotorToSensorRatio;
    return applyConfig();
  }

  @Override
  public boolean configPID(double p, double i, double d, int slot) {
    if (slot == 0) {
      config.Slot0.kP = p;
      config.Slot0.kI = i;
      config.Slot0.kD = d;
    } else if (slot == 1) {
      config.Slot1.kP = p;
      config.Slot1.kI = i;
      config.Slot1.kD = d;
    } else if (slot == 2) {
      config.Slot2.kP = p;
      config.Slot2.kI = i;
      config.Slot2.kD = d;
    } else {
      throw new IllegalArgumentException("Only slots 0-2 supported!");
    }
    return applyConfig();
  }

  @Override
  public boolean configFeedforward(
      double s, double v, double a, double g, GravityTypeValue gravityType, int slot) {
    if (slot == 0) {
      config.Slot0.kS = s;
      config.Slot0.kV = v;
      config.Slot0.kA = a;
      config.Slot0.kG = g;
      config.Slot0.GravityType = gravityType;
    } else if (slot == 1) {
      config.Slot1.kS = s;
      config.Slot1.kV = v;
      config.Slot1.kA = a;
      config.Slot1.kG = g;
      config.Slot1.GravityType = gravityType;
    } else if (slot == 2) {
      config.Slot2.kS = s;
      config.Slot2.kV = v;
      config.Slot2.kA = a;
      config.Slot2.kG = g;
      config.Slot2.GravityType = gravityType;
    } else {
      throw new IllegalArgumentException("Only slots 0-2 supported!");
    }
    return applyConfig();
  }

  @Override
  public boolean configMotionMagic(double maxVelocity, double maxAcceleration, double maxJerk) {
    config.MotionMagic.MotionMagicCruiseVelocity = maxVelocity;
    config.MotionMagic.MotionMagicAcceleration = maxAcceleration;
    config.MotionMagic.MotionMagicJerk = maxJerk;
    motionMagic = true;
    return applyConfig();
  }

  @Override
  public boolean configFieldOrientedControl(boolean enabled) {
    percentControl.withEnableFOC(enabled);
    voltageControl.withEnableFOC(enabled);
    positionControl.withEnableFOC(enabled);
    magicPositionControl.withEnableFOC(enabled);
    velocityControl.withEnableFOC(enabled);
    magicVelocityControl.withEnableFOC(enabled);
    enableFieldOrientedControl = (enabled) ? motor.getIsProLicensed().getValue() : false;
    return enableFieldOrientedControl;
  }

  @Override
  public boolean getFieldOrientedControlEnabled() {
    return enableFieldOrientedControl;
  }

  @Override
  public boolean configSupplyCurrentLimit(
      double lowerLimit, double higherLimit, double higherLimitTime) {
    if (higherLimitTime == 0) { // A time of 0 disables the lower limit rather than the upper limit
      higherLimit = lowerLimit;
    }
    config.CurrentLimits.SupplyCurrentLimitEnable = true;
    config.CurrentLimits.SupplyCurrentLowerLimit = lowerLimit;
    config.CurrentLimits.SupplyCurrentLimit = higherLimit;
    config.CurrentLimits.SupplyCurrentLowerTime = higherLimitTime;
    return applyConfig();
  }

  @Override
  public boolean configStatorCurrentLimit(double limit) {
    config.CurrentLimits.StatorCurrentLimitEnable = true;
    config.CurrentLimits.StatorCurrentLimit = limit;
    return applyConfig();
  }

  @Override
  public boolean configSoftLimits(double min, double max) {
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ReverseSoftLimitThreshold = min;
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = true;
    config.SoftwareLimitSwitch.ForwardSoftLimitThreshold = max;
    return applyConfig();
  }

  @Override
  public boolean enableSoftLimits(boolean enabled) {
    config.SoftwareLimitSwitch.ReverseSoftLimitEnable = enabled;
    config.SoftwareLimitSwitch.ForwardSoftLimitEnable = enabled;
    return applyConfig();
  }

  @Override
  public boolean configHardLimits(HardLimitType min, HardLimitType max) {
    config.HardwareLimitSwitch.ReverseLimitEnable = (min != HardLimitType.DISABLED);
    config.HardwareLimitSwitch.ReverseLimitType =
        (min == HardLimitType.NORMALLY_CLOSED
            ? ReverseLimitTypeValue.NormallyClosed
            : ReverseLimitTypeValue.NormallyOpen);
    config.HardwareLimitSwitch.ForwardLimitEnable = (max != HardLimitType.DISABLED);
    config.HardwareLimitSwitch.ForwardLimitType =
        (max == HardLimitType.NORMALLY_CLOSED
            ? ForwardLimitTypeValue.NormallyClosed
            : ForwardLimitTypeValue.NormallyOpen);
    return applyConfig();
  }

  @Override
  public boolean configAllowMusicDuringDisable(boolean allowMusicDuringDisable) {
    config.Audio.AllowMusicDurDisable = allowMusicDuringDisable;
    return applyConfig();
  }

  @Override
  public boolean configPositionUpdateFrequency(double freq) {
    return positionSignal.setUpdateFrequency(freq).isOK();
  }

  @Override
  public boolean configVelocityUpdateFrequency(double freq) {
    return velocitySignal.setUpdateFrequency(freq).isOK();
  }

  @Override
  public boolean becomeInstrument(Orchestra orchestra, int trackNumber) {
    return orchestra.addInstrument(motor, trackNumber).isOK();
  }

  @Override
  protected void setPercentInternal(double percent) {
    motor.setControl(percentControl.withOutput(percent));
  }

  @Override
  protected void setVoltageInternal(double voltage) {
    motor.setControl(voltageControl.withOutput(voltage));
  }

  @Override
  protected void setTargetPositionInternal(
      double position, double velocity, double feedforward, int slot) {
    if (motionMagic) {
      motor.setControl(
          magicPositionControl.withPosition(position).withFeedForward(feedforward).withSlot(slot));
    } else {
      if (enableFieldOrientedControl) {
        motor.setControl(
            positionTorqueCurrentControl
                .withPosition(position)
                .withVelocity(velocity)
                .withFeedForward(feedforward)
                .withSlot(slot));
      } else {
        motor.setControl(
            positionControl
                .withPosition(position)
                .withVelocity(velocity)
                .withFeedForward(feedforward)
                .withSlot(slot));
      }
    }
  }

  @Override
  protected void setTargetVelocityInternal(
      double velocity, double acceleration, double feedforward, int slot) {
    if (motionMagic) {
      motor.setControl(
          magicVelocityControl
              .withVelocity(velocity)
              .withAcceleration(acceleration)
              .withFeedForward(feedforward)
              .withSlot(slot));
    } else {
      if (enableFieldOrientedControl) {
        motor.setControl(
            velocityTorqueCurrentControl
                .withVelocity(velocity)
                .withAcceleration(acceleration)
                .withFeedForward(feedforward)
                .withSlot(slot));
      } else {
        motor.setControl(
            velocityControl
                .withVelocity(velocity)
                .withAcceleration(acceleration)
                .withFeedForward(feedforward)
                .withSlot(slot));
      }
    }
  }

  @Override
  protected void setNeutralModeInternal(boolean brake) {
    NeutralModeValue neutralMode = brake ? NeutralModeValue.Brake : NeutralModeValue.Coast;
    config.MotorOutput.NeutralMode = neutralMode;
    motor.setNeutralMode(neutralMode);
  }

  @Override
  protected void applyNeutralModeInternal() {
    motor.setControl(neutralControl);
  }

  @Override
  public Set<StatusSignal<?>> getStatusSignals() {
    return signals;
  }

  @Override
  public void updateInputs() {
    inputs.position = positionSignal.getValueAsDouble();
    inputs.positionTimestamp = Timer.getTimestamp() - positionSignal.getTimestamp().getLatency();
    inputs.velocity = velocitySignal.getValueAsDouble();
    inputs.velocityTimestamp = Timer.getTimestamp() - velocitySignal.getTimestamp().getLatency();
    inputs.supplyCurrent = supplyCurrentSignal.getValueAsDouble();
    inputs.statorCurrent = statorCurrentSignal.getValueAsDouble();
    inputs.torqueCurrent = torqueCurrentSignal.getValueAsDouble();
    inputs.supplyVoltage = supplyVoltageSignal.getValueAsDouble();
    inputs.torqueVoltage = torqueVoltageSignal.getValueAsDouble();
    inputs.forwardLimitSwitch = motor.getForwardLimit().getValue().value == 0;
    inputs.reverseLimitSwitch = motor.getReverseLimit().getValue().value == 0;

    Logger.processInputs(getName(), inputs);
  }
}
