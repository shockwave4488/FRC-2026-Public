package frc4488.lib.devices.motors.rev;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import frc4488.lib.devices.motors.Motor;
import frc4488.lib.hardwareio.SparkMaxIOInputsAutoLogged;
import frc4488.robot.constants.Constants;

public abstract class REVMotor extends Motor {

  public static REVMotor create(
      String name,
      int motorID,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake) {
    if (Constants.IS_REPLAY) {
      return new ReplayREVMotor(name, disabledBrake, enabledBrake, sStoppedBrake);
    }
    return new RealREVMotor(name, motorID, disabledBrake, enabledBrake, sStoppedBrake);
  }

  public static REVMotor createSimulatable(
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
    if (Constants.IS_REPLAY) {
      return new ReplayREVMotor(name, disabledBrake, enabledBrake, sStoppedBrake);
    }
    if (RobotBase.isSimulation()) {
      return new SimREVMotor(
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
    return new RealREVMotor(name, motorID, disabledBrake, enabledBrake, sStoppedBrake);
  }

  private static final double BACKUP_LIMIT_SCALAR = 1.5;
  protected boolean useMaxMotion = false;

  protected final SparkMaxIOInputsAutoLogged inputs;

  public REVMotor(String name, boolean disabledBrake, boolean enabledBrake, boolean sStoppedBrake) {
    super(name, disabledBrake, enabledBrake, sStoppedBrake);
    inputs = new SparkMaxIOInputsAutoLogged();
  }

  public abstract boolean configUseAbsoluteEncoder(boolean useAbsoluteEncoder);

  public abstract boolean configInvertedAbsoluteEncoder(boolean inverted);

  /**
   * @param iZone Forces the integral term of PID to be 0 when the error is above this value
   * @param slot
   */
  public abstract boolean configIZone(double iZone, int slot);

  /**
   * @param iZone Forces the integral term of PID to be 0 when the error is above this value
   */
  public boolean configIZone(double iZone) {
    return configIZone(iZone, 0);
  }

  // TODO: Add to TalonFXMotor with this being manually calculated
  /**
   * @param min In rotations
   * @param max In rotations
   */
  public abstract boolean configPIDWrapping(double min, double max);

  /**
   * @param maxVelocity In rotations per second
   * @param maxAcceleration In rotations per second^2
   */
  public abstract boolean configMaxMotion(double maxVelocity, double maxAcceleration);

  public abstract boolean configVoltageCompensation(double nominalVoltage);

  /**
   * @param idealLimit Uses voltage regulation to keep the stator current within this limit
   * @param backupLimit If voltage regulation is not enough, this will cut all power momentarily to
   *     keep the current within this limit
   */
  public abstract boolean configStatorCurrentLimit(double idealLimit, double backupLimit);

  /**
   * Sets the backup limit to be slightly higher than the inputted limit (see {@link
   * REVMotor#BACKUP_LIMIT_SCALAR})
   *
   * @see #configStatorCurrentLimit(double, double)
   */
  @Override
  public boolean configStatorCurrentLimit(double limit) {
    return configStatorCurrentLimit(limit, limit * BACKUP_LIMIT_SCALAR);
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
  public double getPosition() {
    return inputs.position;
  }

  @Override
  public double getVelocity() {
    return inputs.velocity;
  }

  @Override
  public double getPositionTimestamp() {
    return Timer.getFPGATimestamp();
  }

  @Override
  public double getStatorCurrent() {
    return inputs.statorCurrent;
  }

  public boolean getForwardLimitSwitch() {
    return inputs.forwardLimitSwitch;
  }

  public boolean getReverseLimitSwitch() {
    return inputs.reverseLimitSwitch;
  }
}
