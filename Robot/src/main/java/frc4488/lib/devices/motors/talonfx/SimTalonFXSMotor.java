package frc4488.lib.devices.motors.talonfx;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.signals.ExternalFeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.GravityTypeValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.Timer;
import frc4488.lib.devices.motors.HardLimitType;
import frc4488.lib.devices.motors.Motor;
import frc4488.lib.devices.motors.SimMotor;
import frc4488.lib.devices.motors.SimMotorImpl;
import frc4488.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;

public class SimTalonFXSMotor extends TalonFXSMotor implements SimMotor {

  private final SimMotorImpl sim;
  private SimTalonFXSMotor follow;

  SimTalonFXSMotor(
      String name,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake,
      DCMotor motor,
      double momentOfInertia,
      double externalTorque,
      double staticFriction,
      double dynamicFriction,
      boolean minHardLimitTriggered,
      boolean maxHardLimitTriggered) {
    super(name, disabledBrake, enabledBrake, sStoppedBrake);
    sim =
        new SimMotorImpl(
            disabledBrake,
            motor,
            momentOfInertia,
            externalTorque,
            staticFriction,
            dynamicFriction,
            minHardLimitTriggered,
            maxHardLimitTriggered,
            3);
  }

  @Override
  public void setPosition(double pos) {
    sim.setPosition(pos);
    inputs.position = pos;
  }

  @Override
  public void setVelocity(double vel) {
    sim.setVelocity(vel);
    inputs.velocity = vel;
  }

  @Override
  public void setMomentOfInertia(double value) {
    sim.setMomentOfInertia(value);
  }

  @Override
  public void setExternalTorque(double value) {
    sim.setExternalTorque(value);
  }

  @Override
  public void setFrictionTorque(double staticFriction, double dynamicFriction) {
    sim.setFrictionTorque(staticFriction, dynamicFriction);
  }

  @Override
  public void setMass(double value) {
    sim.setMass(value);
  }

  @Override
  public void setExternalForce(double value) {
    sim.setExternalForce(value);
  }

  @Override
  public void setFrictionForce(double staticFriction, double dynamicFriction) {
    sim.setFrictionForce(staticFriction, dynamicFriction);
  }

  @Override
  public void setMinHardLimitTriggered(boolean value) {
    sim.setMinHardLimitTriggered(value);
  }

  @Override
  public void setMaxHardLimitTriggered(boolean value) {
    sim.setMaxHardLimitTriggered(value);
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
    if (parent instanceof SimTalonFXSMotor simParent) {
      follow = simParent;
    } else {
      follow = null;
    }
    return true;
  }

  @Override
  public boolean configInverted(boolean inverted) {
    return true;
  }

  @Override
  public boolean configGearRatio(double gearRatio) {
    sim.setGearRatio(gearRatio);
    return true;
  }

  @Override
  public boolean configLinearRadius(double linearRadius) {
    sim.setLinearRadius(linearRadius);
    return true;
  }

  @Override
  protected boolean configZero(double zero, double currentPosition) {
    sim.setPosition(currentPosition);
    return true;
  }

  @Override
  public boolean configEncoderSource(
      ExternalFeedbackSensorSourceValue source,
      int id,
      double rotorOffset,
      double rotorToSensorRatio) {
    sim.setRotorToSensorRatio(rotorToSensorRatio);
    return true;
  }

  @Override
  public boolean configPID(double p, double i, double d, int slot) {
    sim.setPID(p, i, d, slot);
    return true;
  }

  @Override
  public boolean configFeedforward(
      double s, double v, double a, double g, GravityTypeValue gravityType, int slot) {
    sim.setFeedforward(s, v, a, g, gravityType, slot);
    return true;
  }

  @Override
  public boolean configMotionMagic(double maxVelocity, double maxAcceleration, double maxJerk) {
    sim.setProfiling(maxVelocity, maxAcceleration, maxJerk);
    return true;
  }

  @Override
  public boolean configFieldOrientedControl(boolean enabled) {
    return true;
  }

  @Override
  public boolean configSupplyCurrentLimit(
      double lowerLimit, double higherLimit, double higherLimitTime) {
    sim.setSupplyCurrentLimit(lowerLimit, higherLimit, higherLimitTime);
    return true;
  }

  @Override
  public boolean configStatorCurrentLimit(double limit) {
    sim.setStatorCurrentLimit(limit);
    return true;
  }

  @Override
  public boolean configSoftLimits(double min, double max) {
    sim.setSoftLimits(min, max);
    return true;
  }

  // doesn't need implementation because the simulation zero remains accurate
  @Override
  public boolean enableSoftLimits(boolean enabled) {
    return true;
  }

  @Override
  public boolean configHardLimits(HardLimitType min, HardLimitType max) {
    sim.setHardLimits(min, max);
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
  protected void setPercentInternal(double percent) {
    sim.setPercentControl(percent);
  }

  @Override
  protected void setVoltageInternal(double voltage) {
    sim.setVoltageControl(voltage);
  }

  @Override
  protected void setTargetPositionInternal(
      double position, double velocity, double feedforward, int slot) {
    sim.setTargetPositionControl(position, velocity, feedforward, slot);
  }

  @Override
  protected void setTargetVelocityInternal(
      double velocity, double acceleration, double feedforward, int slot) {
    sim.setTargetVelocityControl(velocity, acceleration, feedforward, slot);
  }

  @Override
  protected void setNeutralModeInternal(boolean brake) {
    sim.setNeutralMode(brake);
  }

  @Override
  protected void applyNeutralModeInternal() {
    sim.setNeutralModeControl();
  }

  @Override
  public void updateInputs() {
    if (follow == null) {
      sim.periodic();

      inputs.position = sim.getPosition();
      inputs.positionTimestamp = Timer.getTimestamp();
      inputs.velocity = sim.getVelocity();
      inputs.velocityTimestamp = Timer.getTimestamp();
      inputs.supplyCurrent = sim.getSupplyCurrent();
      inputs.statorCurrent = Math.abs(sim.getTorqueCurrent());
      inputs.torqueCurrent = sim.getTorqueCurrent();
      inputs.supplyVoltage = Constants.NOMINAL_BATTERY_VOLTAGE;
      inputs.torqueVoltage = sim.getTorqueVoltage();
    } else {
      inputs.position = follow.inputs.position;
      inputs.positionTimestamp = follow.inputs.positionTimestamp;
      inputs.velocity = follow.inputs.velocity;
      inputs.velocityTimestamp = follow.inputs.velocityTimestamp;
      inputs.supplyCurrent = follow.inputs.supplyCurrent;
      inputs.statorCurrent = follow.inputs.statorCurrent;
      inputs.torqueCurrent = follow.inputs.torqueCurrent;
      inputs.supplyVoltage = follow.inputs.supplyVoltage;
      inputs.torqueVoltage = follow.inputs.torqueVoltage;
    }

    Logger.processInputs(getName(), inputs);
  }
}
