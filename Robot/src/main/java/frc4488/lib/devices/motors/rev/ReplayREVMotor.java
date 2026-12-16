package frc4488.lib.devices.motors.rev;

import com.ctre.phoenix6.signals.GravityTypeValue;
import frc4488.lib.devices.motors.HardLimitType;
import frc4488.lib.devices.motors.Motor;
import org.littletonrobotics.junction.Logger;

public class ReplayREVMotor extends REVMotor {

  ReplayREVMotor(String name, boolean disabledBrake, boolean enabledBrake, boolean sStoppedBrake) {
    super(name, disabledBrake, enabledBrake, sStoppedBrake);
  }

  @Override
  protected boolean applyConfigInternal() {
    return true;
  }

  @Override
  public boolean configMaxMotion(double maxVelocity, double maxAcceleration) {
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
  public boolean configUseAbsoluteEncoder(boolean useAbsoluteEncoder) {
    return true;
  }

  @Override
  public boolean configInvertedAbsoluteEncoder(boolean inverted) {
    return true;
  }

  @Override
  public boolean configPID(double p, double i, double d, int slot) {
    return true;
  }

  @Override
  public boolean configIZone(double iZone, int slot) {
    return true;
  }

  @Override
  public boolean configPIDWrapping(double min, double max) {
    return true;
  }

  @Override
  public boolean configFeedforward(
      double s, double v, double a, double g, GravityTypeValue gravityType, int slot) {
    return true;
  }

  @Override
  public boolean configVoltageCompensation(double nominalVoltage) {
    return true;
  }

  @Override
  public boolean configStatorCurrentLimit(double idealLimit, double backupLimit) {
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
