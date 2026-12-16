package frc4488.lib.devices.motors.talonfx;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.signals.ExternalFeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import frc4488.lib.devices.motors.HardLimitType;
import frc4488.lib.devices.motors.Motor;
import org.littletonrobotics.junction.Logger;

public class ReplayTalonFXSMotor extends TalonFXSMotor {

  ReplayTalonFXSMotor(
      String name, boolean disabledBrake, boolean enabledBrake, boolean sStoppedBrake) {
    super(name, disabledBrake, enabledBrake, sStoppedBrake);
  }

  @Override
  protected boolean applyConfigInternal() {
    return true;
  }

  @Override
  protected boolean applyFollow() {
    return true;
  }

  @Override
  public boolean configFollow(Motor parent, boolean inverted) {
    return true;
  }

  @Override
  public boolean configInverted(boolean inverted) {
    return true;
  }

  @Override
  public boolean configGearRatio(double gearRatio) {
    return true;
  }

  @Override
  public boolean configLinearRadius(double linearRadius) {
    return true;
  }

  @Override
  protected boolean configZero(double zero, double currentPosition) {
    return true;
  }

  @Override
  public boolean configEncoderSource(
      ExternalFeedbackSensorSourceValue source,
      int id,
      double rotorOffset,
      double rotorToSensorRatio) {
    return true;
  }

  @Override
  public boolean configPID(double p, double i, double d, int slot) {
    return true;
  }

  @Override
  public boolean configFeedforward(
      double s, double v, double a, double g, GravityTypeValue gravityType, int slot) {
    return true;
  }

  @Override
  public boolean configMotionMagic(double maxVelocity, double maxAcceleration, double maxJerk) {
    return true;
  }

  @Override
  public boolean configFieldOrientedControl(boolean enabled) {
    return true;
  }

  @Override
  public boolean configSupplyCurrentLimit(
      double lowerLimit, double higherLimit, double higherLimitTime) {
    return true;
  }

  @Override
  public boolean configStatorCurrentLimit(double limit) {
    return true;
  }

  @Override
  public boolean configSoftLimits(double min, double max) {
    return true;
  }

  @Override
  public boolean enableSoftLimits(boolean enabled) {
    return true;
  }

  @Override
  public boolean configHardLimits(HardLimitType min, HardLimitType max) {
    return true;
  }

  @Override
  public boolean configAllowMusicDuringDisable(boolean allowMusicDuringDisable) {
    return true;
  }

  @Override
  public boolean configPositionUpdateFrequency(double freq) {
    return true;
  }

  @Override
  public boolean configVelocityUpdateFrequency(double freq) {
    return true;
  }

  @Override
  public boolean becomeInstrument(Orchestra orchestra, int trackNumber) {
    return true;
  }

  @Override
  protected void setPercentInternal(double percent) {}

  @Override
  protected void setVoltageInternal(double voltage) {}

  @Override
  protected void setTargetPositionInternal(
      double position, double velocity, double feedforward, int slot) {}

  @Override
  protected void setTargetVelocityInternal(
      double velocity, double acceleration, double feedforward, int slot) {}

  @Override
  protected void setNeutralModeInternal(boolean brake) {}

  @Override
  protected void applyNeutralModeInternal() {}

  @Override
  public void updateInputs() {
    Logger.processInputs(getName(), inputs);
  }
}
