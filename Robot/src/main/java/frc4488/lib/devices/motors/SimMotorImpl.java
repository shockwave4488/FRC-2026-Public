package frc4488.lib.devices.motors;

import static frc4488.robot.constants.Constants.TAU;

import com.ctre.phoenix6.signals.GravityTypeValue;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj.Timer;
import frc4488.lib.devices.motors.controls.Feedforward;
import frc4488.lib.devices.motors.controls.NeutralSimControl;
import frc4488.lib.devices.motors.controls.PositionSimControl;
import frc4488.lib.devices.motors.controls.ProfiledPositionSimControl;
import frc4488.lib.devices.motors.controls.ProfiledVelocitySimControl;
import frc4488.lib.devices.motors.controls.SimControl;
import frc4488.lib.devices.motors.controls.VelocitySimControl;
import frc4488.lib.devices.motors.controls.VoltageSimControl;
import frc4488.robot.constants.Constants;

public class SimMotorImpl implements SimMotor {

  /**
   * Decrease to improve simulation precision, increase to improve performance (increasing this too
   * much will break the simulation)
   */
  private static final double dt = 0.0001;

  /** In RADIANS */
  private static final double MAX_STATIC_FRICTION_VELOCITY = 0.001;

  private final DCMotor motorWithoutRatio;
  private DCMotor motor;
  private double momentOfInertia;
  private double externalTorque;
  private double staticFriction;
  private double dynamicFriction;
  private boolean minHardLimitTriggered;
  private boolean maxHardLimitTriggered;
  private double gearRatio;
  private double linearCircumference;
  private double rotorToSensorRatio;

  /** In RADIANS */
  private double pos;

  /** In RADIANS per second */
  private double vel;

  private double voltage;
  private double supplyCurrent;
  private double torqueCurrent;
  private double overLowerCurrentLimitStartTime;
  private boolean neutralBrake;
  private NeutralSimControl disabledControl;
  private SimControl control;

  /** In RADIANS */
  private final PIDController[] pid;

  /** In RADIANS */
  private final Feedforward[] feedforward;

  /** In rotations */
  private TrapezoidProfile posProfile;

  /** In rotations */
  private TrapezoidProfile velProfile;

  private final boolean[] velocityPIDs;

  private double supplyLowerCurrentLimit;
  private double supplyHigherCurrentLimit;
  private double supplyHigherCurrentLimitTime;
  private double statorCurrentLimit;

  /** In RADIANS */
  private double softLimitMin;

  /** In RADIANS */
  private double softLimitMax;

  private HardLimitType hardLimitMin;
  private HardLimitType hardLimitMax;

  public SimMotorImpl(
      boolean disabledBrake,
      DCMotor motor,
      double momentOfInertia,
      double externalTorque,
      double staticFriction,
      double dynamicFriction,
      boolean minHardLimitTriggered,
      boolean maxHardLimitTriggered,
      int numPidSlots) {
    this.motorWithoutRatio = motor;
    this.motor = motor;
    this.momentOfInertia = momentOfInertia;
    this.externalTorque = externalTorque;
    this.staticFriction = staticFriction;
    this.dynamicFriction = dynamicFriction;
    this.minHardLimitTriggered = minHardLimitTriggered;
    this.maxHardLimitTriggered = maxHardLimitTriggered;
    this.gearRatio = 1;
    this.linearCircumference = 1;
    this.rotorToSensorRatio = 1;

    overLowerCurrentLimitStartTime = -1;
    neutralBrake = disabledBrake;
    disabledControl = new NeutralSimControl(neutralBrake);
    control = disabledControl;

    pid = new PIDController[numPidSlots];
    feedforward = new Feedforward[numPidSlots];
    for (int i = 0; i < numPidSlots; i++) {
      pid[i] = new PIDController(0, 0, 0);
      feedforward[i] = Feedforward.forElevator(0, 0, 0, 0);
    }
    velocityPIDs = new boolean[numPidSlots];

    supplyLowerCurrentLimit = Double.MAX_VALUE;
    supplyHigherCurrentLimit = Double.MAX_VALUE;
    supplyHigherCurrentLimitTime = 0;
    statorCurrentLimit = Double.MAX_VALUE;

    softLimitMin = -Double.MAX_VALUE;
    softLimitMax = Double.MAX_VALUE;
    hardLimitMin = HardLimitType.DISABLED;
    hardLimitMax = HardLimitType.DISABLED;
  }

  @Override
  public double getPosition() {
    return pos / TAU;
  }

  @Override
  public double getVelocity() {
    return vel / TAU;
  }

  @Override
  public double getTorqueVoltage() {
    return voltage;
  }

  @Override
  public double getSupplyCurrent() {
    return supplyCurrent;
  }

  @Override
  public double getTorqueCurrent() {
    return torqueCurrent;
  }

  @Override
  public void setPosition(double pos) {
    this.pos = pos * TAU;
    resetPID();
  }

  @Override
  public void setVelocity(double vel) {
    this.vel = vel * TAU;
    resetPID();
  }

  @Override
  public void setMomentOfInertia(double value) {
    momentOfInertia = value;
  }

  @Override
  public void setExternalTorque(double value) {
    externalTorque = value;
  }

  @Override
  public void setFrictionTorque(double staticFriction, double dynamicFriction) {
    this.staticFriction = staticFriction;
    this.dynamicFriction = dynamicFriction;
  }

  @Override
  public void setMass(double value) {
    setMomentOfInertia(value * linearCircumference * linearCircumference);
  }

  @Override
  public void setExternalForce(double value) {
    setExternalTorque(value * linearCircumference);
  }

  @Override
  public void setFrictionForce(double staticFriction, double dynamicFriction) {
    setFrictionTorque(staticFriction * linearCircumference, dynamicFriction * linearCircumference);
  }

  @Override
  public void setMinHardLimitTriggered(boolean value) {
    minHardLimitTriggered = value;
  }

  @Override
  public void setMaxHardLimitTriggered(boolean value) {
    maxHardLimitTriggered = value;
  }

  public void setGearRatio(double gearRatio) {
    this.gearRatio = gearRatio;
    motor = motorWithoutRatio.withReduction(gearRatio * rotorToSensorRatio / linearCircumference);
  }

  public void setLinearRadius(double linearRadius) {
    this.linearCircumference = linearRadius * TAU;
    motor = motorWithoutRatio.withReduction(gearRatio * rotorToSensorRatio / linearCircumference);
  }

  public void setRotorToSensorRatio(double rotorToSensorRatio) {
    this.rotorToSensorRatio = rotorToSensorRatio;
    motor = motorWithoutRatio.withReduction(gearRatio * rotorToSensorRatio / linearCircumference);
  }

  public void setPID(double p, double i, double d, int slot) {
    pid[slot].setPID(p * TAU, i * TAU, d * TAU);
  }

  public void setIZone(double iZone, int slot) {
    pid[slot].setIZone(iZone * TAU);
  }

  public void setPIDWrapping(double min, double max) {
    for (PIDController pid : this.pid) {
      pid.enableContinuousInput(min * TAU, max * TAU);
    }
  }

  public void setFeedforward(
      double s, double v, double a, double g, GravityTypeValue gravityType, int slot) {
    feedforward[slot] =
        switch (gravityType) {
          case Elevator_Static -> Feedforward.forElevator(s, v * TAU, a * TAU, g);
          case Arm_Cosine -> Feedforward.forArm(s, v * TAU, a * TAU, g);
        };
  }

  public void setProfiling(double maxVelocity, double maxAcceleration, double maxJerk) {
    posProfile =
        new TrapezoidProfile(new TrapezoidProfile.Constraints(maxVelocity, maxAcceleration));
    velProfile =
        new TrapezoidProfile(
            new TrapezoidProfile.Constraints(
                maxAcceleration, maxJerk == 0 ? Double.MAX_VALUE : maxJerk));
  }

  public void setSupplyCurrentLimit(double lowerLimit, double higherLimit, double higherLimitTime) {
    supplyLowerCurrentLimit = lowerLimit;
    supplyHigherCurrentLimit = higherLimit;
    supplyHigherCurrentLimitTime = higherLimitTime;
  }

  public void setStatorCurrentLimit(double limit) {
    statorCurrentLimit = limit;
  }

  public void setSoftLimits(double min, double max) {
    softLimitMin = min * TAU;
    softLimitMax = max * TAU;
  }

  public void setHardLimits(HardLimitType min, HardLimitType max) {
    hardLimitMin = min;
    hardLimitMax = max;
  }

  public void setPercentControl(double percent) {
    control = new VoltageSimControl(motor.nominalVoltageVolts * percent);
  }

  public void setVoltageControl(double voltage) {
    control = new VoltageSimControl(voltage);
  }

  public void setTargetPositionControl(
      double position, double velocity, double feedforward, int slot) {
    SimControl newControl;

    if (posProfile == null) {
      newControl = new PositionSimControl(position * TAU, velocity * TAU, feedforward, slot);
    } else {
      newControl =
          new ProfiledPositionSimControl(position * TAU, velocity * TAU, feedforward, slot);
    }
    if (newControl.equals(control)) {
      return;
    }
    control = newControl;
    velocityPIDs[slot] = false;
    resetPID(slot, position * TAU);
  }

  public void setTargetVelocityControl(
      double velocity, double acceleration, double feedforward, int slot) {
    SimControl newControl;

    if (velProfile == null) {
      newControl = new VelocitySimControl(velocity * TAU, acceleration * TAU, feedforward, slot);
    } else {
      newControl =
          new ProfiledVelocitySimControl(velocity * TAU, acceleration * TAU, feedforward, slot);
    }
    if (newControl.equals(control)) {
      return;
    }
    control = newControl;
    velocityPIDs[slot] = true;
    resetPID(slot, velocity * TAU);
  }

  public void setNeutralMode(boolean brake) {
    neutralBrake = brake;
    disabledControl = new NeutralSimControl(neutralBrake);
  }

  public void setNeutralModeControl() {
    control = new NeutralSimControl(neutralBrake);
  }

  private void resetPID(int slot, Double setpoint) {
    PIDController pid = this.pid[slot];
    pid.reset();

    // Initialize prevError for derivative
    double measurement = (velocityPIDs[slot] ? vel : pos);
    if (setpoint == null) {
      pid.calculate(measurement);
    } else {
      pid.calculate(measurement, setpoint);
    }
  }

  private void resetPID() {
    for (int i = 0; i < pid.length; i++) {
      resetPID(i, null);
    }
    control.resetPID();
  }

  public void periodic() {
    SimControl control = (RobotState.isDisabled() ? disabledControl : this.control);
    voltage = control.calcVoltage(motor, pos, vel, pid, feedforward, posProfile, velProfile);
    voltage = Math.max(-motor.nominalVoltageVolts, Math.min(motor.nominalVoltageVolts, voltage));

    torqueCurrent = calcCurrent(pos, vel, voltage);
    supplyCurrent = torqueCurrent * voltage / motor.nominalVoltageVolts;

    for (int i = 0; i < Constants.ROBOT_LOOP_SECONDS / dt; i++) {
      double torque =
          motor.getTorque(calcCurrent(pos, vel, voltage)) * linearCircumference + externalTorque;
      if (Math.abs(vel) < MAX_STATIC_FRICTION_VELOCITY) {
        if (Math.abs(torque) <= staticFriction) {
          torque = 0;
        } else {
          torque -= staticFriction * Math.signum(torque);
        }
      } else {
        torque -= dynamicFriction * Math.signum(vel);
      }
      double accel = torque / momentOfInertia / linearCircumference;

      vel += accel * dt;
      pos += vel * dt;
    }
  }

  private double calcCurrent(double pos, double vel, double voltage) {
    double current = motor.getCurrent(vel, voltage);
    current = Math.max(-statorCurrentLimit, Math.min(statorCurrentLimit, current));

    double currentLimitDueToSupply =
        supplyLowerCurrentLimit * motor.nominalVoltageVolts / Math.abs(voltage);
    if (Math.abs(current) > currentLimitDueToSupply) {
      if (overLowerCurrentLimitStartTime < 0) {
        overLowerCurrentLimitStartTime = Timer.getTimestamp();
      }
      if (Timer.getTimestamp() - overLowerCurrentLimitStartTime <= supplyHigherCurrentLimitTime) {
        currentLimitDueToSupply =
            supplyHigherCurrentLimit * motor.nominalVoltageVolts / Math.abs(voltage);
      }
    } else {
      overLowerCurrentLimitStartTime = -1;
    }
    current = Math.max(-currentLimitDueToSupply, Math.min(currentLimitDueToSupply, current));

    if (current < 0 && (pos <= softLimitMin || hardLimitMin.isLimiting(minHardLimitTriggered))) {
      current = 0;
    }
    if (current > 0 && (pos >= softLimitMax || hardLimitMax.isLimiting(maxHardLimitTriggered))) {
      current = 0;
    }

    return current;
  }
}
