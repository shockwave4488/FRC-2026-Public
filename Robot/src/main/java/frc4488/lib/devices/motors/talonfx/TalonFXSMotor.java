package frc4488.lib.devices.motors.talonfx;

import com.ctre.phoenix6.Orchestra;
import com.ctre.phoenix6.signals.ExternalFeedbackSensorSourceValue;
import com.ctre.phoenix6.signals.MotorArrangementValue;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import frc4488.lib.devices.motors.Motor;
import frc4488.lib.hardwareio.TalonFXIOInputsAutoLogged;
import frc4488.robot.constants.Constants;

public abstract class TalonFXSMotor extends Motor {

  public static TalonFXSMotor create(
      String name,
      int motorID,
      String canbus,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake,
      MotorArrangementValue motorType) {
    if (Constants.IS_REPLAY) {
      return new ReplayTalonFXSMotor(name, disabledBrake, enabledBrake, sStoppedBrake);
    }
    return new RealTalonFXSMotor(
        name, motorID, canbus, disabledBrake, enabledBrake, sStoppedBrake, motorType);
  }

  public static TalonFXSMotor createSimulatable(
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
      boolean maxHardLimitTriggered,
      MotorArrangementValue motorType) {
    if (Constants.IS_REPLAY) {
      return new ReplayTalonFXSMotor(name, disabledBrake, enabledBrake, sStoppedBrake);
    }
    if (RobotBase.isSimulation()) {
      return new SimTalonFXSMotor(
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
    return new RealTalonFXSMotor(
        name, motorID, canbus, disabledBrake, enabledBrake, sStoppedBrake, motorType);
  }

  public static TalonFXSMotor create(
      String name,
      int motorID,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake,
      MotorArrangementValue motorType) {
    return create(name, motorID, "", disabledBrake, enabledBrake, sStoppedBrake, motorType);
  }

  public static TalonFXSMotor createSimulatable(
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
      boolean maxHardLimitTriggered,
      MotorArrangementValue motorType) {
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
        maxHardLimitTriggered,
        motorType);
  }

  protected final TalonFXIOInputsAutoLogged inputs;

  public TalonFXSMotor(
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
      ExternalFeedbackSensorSourceValue source,
      int id,
      double rotorOffset,
      double rotorToSensorRatio);

  /**
   * @param maxVelocity In rotations per second
   * @param maxAcceleration In rotations per second^2
   * @param maxJerk In rotations per second^3
   */
  public abstract boolean configMotionMagic(
      double maxVelocity, double maxAcceleration, double maxJerk);

  @Override
  public abstract boolean configFieldOrientedControl(boolean enabled);

  /**
   * @param lowerLimit After higherLimitTime has elapsed, this is the current limit
   * @param higherLimit A special current limit that only applies for higherLimitTime after
   *     lowerLimit is exceeded
   * @param higherLimitTime How long higherLimit should be the current limit before switching to
   *     lowerLimit
   */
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
