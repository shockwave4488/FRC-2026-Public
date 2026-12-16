package frc4488.lib.devices.motors.talonfx;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.signals.FeedbackSensorSourceValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import frc4488.lib.devices.motors.Motor;
import frc4488.lib.hardwareio.TalonFXIOInputsAutoLogged;
import frc4488.robot.constants.Constants;

public abstract class TalonFXMotor extends Motor {

  public static TalonFXMotor create(
      String name,
      int motorID,
      String canbus,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake) {
    if (Constants.IS_REPLAY) {
      return new ReplayTalonFXMotor(name, disabledBrake, enabledBrake, sStoppedBrake);
    }
    return new RealTalonFXMotor(name, motorID, canbus, disabledBrake, enabledBrake, sStoppedBrake);
  }

  public static TalonFXMotor createSimulatable(
      String name,
      int motorID,
      String canbus,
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
    if (Constants.IS_REPLAY) {
      return new ReplayTalonFXMotor(name, disabledBrake, enabledBrake, sStoppedBrake);
    }
    if (RobotBase.isSimulation()) {
      return new SimTalonFXMotor(
          name,
          disabledBrake,
          enabledBrake,
          sStoppedBrake,
          motor,
          momentOfInertia,
          externalTorque,
          staticFriction,
          dynamicFriction,
          minHardLimitTriggered,
          maxHardLimitTriggered);
    }
    return new RealTalonFXMotor(name, motorID, canbus, disabledBrake, enabledBrake, sStoppedBrake);
  }

  public static TalonFXMotor create(
      String name,
      int motorID,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake) {
    return create(name, motorID, "", disabledBrake, enabledBrake, sStoppedBrake);
  }

  public static TalonFXMotor createSimulatable(
      String name,
      int motorID,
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
    return createSimulatable(
        name,
        motorID,
        "",
        disabledBrake,
        enabledBrake,
        sStoppedBrake,
        motor,
        momentOfInertia,
        externalTorque,
        staticFriction,
        dynamicFriction,
        minHardLimitTriggered,
        maxHardLimitTriggered);
  }

  protected final TalonFXIOInputsAutoLogged inputs;

  public TalonFXMotor(
      String name, boolean disabledBrake, boolean enabledBrake, boolean sStoppedBrake) {
    super(name, disabledBrake, enabledBrake, sStoppedBrake);
    inputs = new TalonFXIOInputsAutoLogged();
  }

  /**
   * Not inverted is counterclockwise rotation, while inverted is clockwise rotation
   *
   * @param inverted
   */
  @Override
  public abstract boolean configInverted(boolean inverted);

  /**
   * @param gearRatio The number of rotations of the sensor that equals one output rotation
   */
  @Override
  public abstract boolean configGearRatio(double gearRatio);

  /** Note that {@link #configGearRatio(double)} is the sensor to mechanism ratio */
  public abstract boolean configEncoderSource(
      FeedbackSensorSourceValue source, int id, double rotorOffset, double rotorToSensorRatio);

  /**
   * @param maxVelocity In rotations per second
   * @param maxAcceleration In rotations per second^2
   * @param maxJerk In rotations per second^3
   */
  public abstract boolean configMotionMagic(
      double maxVelocity, double maxAcceleration, double maxJerk);

  @Override
  public abstract boolean configFieldOrientedControl(boolean enabled);

  @Override
  public abstract boolean configSupplyCurrentLimit(
      double lowerLimit, double higherLimit, double higherLimitTime);

  public boolean configSupplyCurrentLimit(double limit) {
    return configSupplyCurrentLimit(limit, limit, 0);
  }

  public abstract boolean configAllowMusicDuringDisable(boolean allowMusicDuringDisable);

  public abstract boolean configPositionUpdateFrequency(double freq);

  public abstract boolean configVelocityUpdateFrequency(double freq);

  public abstract boolean becomeInstrument(Orchestra orchestra, int trackNumber);

  @Override
  public double getPosition() {
    return inputs.position;
  }

  @Override
  public double getPositionTimestamp() {
    return inputs.positionTimestamp;
  }

  @Override
  public double getVelocity() {
    return inputs.velocity;
  }

  public double getVelocityTimestamp() {
    return inputs.velocityTimestamp;
  }

  /**
   * @return The current going into the motor controller from the battery
   * @see #getStatorCurrent()
   * @see #getTorqueCurrent()
   */
  public double getSupplyCurrent() {
    return inputs.supplyCurrent;
  }

  /**
   * @return The current running through the motor, regardless of direction
   * @see #getSupplyCurrent()
   * @see #getTorqueCurrent()
   */
  @Override
  public double getStatorCurrent() {
    return inputs.statorCurrent;
  }

  /**
   * @return The current running through the motor, inverted when running backward
   * @see #getSupplyCurrent()
   * @see #getStatorCurrent()
   */
  public double getTorqueCurrent() {
    return inputs.torqueCurrent;
  }

  /**
   * @return The voltage going into the motor controller from the battery
   * @see #getTorqueVoltage()
   */
  public double getSupplyVoltage() {
    return inputs.supplyVoltage;
  }

  /**
   * @return The voltage going into the motor from the motor controller, inverted when running
   *     backward
   * @see #getSupplyVoltage()
   */
  public double getTorqueVoltage() {
    return inputs.torqueVoltage;
  }

  public boolean getForwardLimitSwitch() {
    return inputs.forwardLimitSwitch;
  }

  public boolean getReverseLimitSwitch() {
    return inputs.reverseLimitSwitch;
  }
}
