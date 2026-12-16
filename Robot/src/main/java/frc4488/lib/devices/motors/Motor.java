package frc4488.lib.devices.motors;

import com.ctre.phoenix6.signals.GravityTypeValue;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc4488.lib.hardwareio.GenericIO;
import frc4488.lib.misc.Util;
import frc4488.robot.constants.Constants;
import frc4488.robot.subsystems.SStoppable;
import org.littletonrobotics.junction.Logger;

/**
 * Wraps around motors to make sure that s-stop is followed. Subsystems should setup the actual
 * motor in the constructor, and then only save the Motor wrapper rather than the actual motor in a
 * field. <br>
 * <br>
 * <strong>WARNING: CALL ALL FOUR STATE METHODS:</strong> <code>onStart</code>, <code>onStop</code>,
 * <code>onSStop</code>, <code>onSRestart</code>
 */
public abstract class Motor implements SStoppable, GenericIO {

  private static final int DEFAULT_RETRIES = 5;

  protected final String name;

  private final boolean disabledBrake;
  private final boolean enabledBrake;
  private final boolean sStoppedBrake;
  private final Alert failedConfigAlert;
  private Boolean currentNeutralMode;
  private boolean coastMode;
  private boolean sStopped;

  protected boolean delayConfig;
  private boolean failedConfig;
  private double zero;

  public Motor(String name, boolean disabledBrake, boolean enabledBrake, boolean sStoppedBrake) {
    this.name = name;
    this.disabledBrake = disabledBrake;
    this.enabledBrake = enabledBrake;
    this.sStoppedBrake = sStoppedBrake;
    this.failedConfigAlert = new Alert("Motor " + name + " failed to configure!", AlertType.kError);
  }

  public String getName() {
    return name;
  }

  protected abstract boolean applyConfigInternal();

  protected final boolean applyConfig() {
    boolean configResult = applyConfigInternal();
    failedConfig = !configResult;
    failedConfigAlert.set(failedConfig && !sStopped);
    return configResult;
  }

  protected abstract boolean applyFollow();

  /**
   * Delays sending an updated config to the motor until the end of the {@link Runnable}
   *
   * @param batchConfigurator What should be ran without sending the updated config
   * @param retries How many times the config should attempt to apply if it fails
   * @implNote This is not thread safe!
   */
  public boolean batchConfig(Runnable batchConfigurator, int retries) {
    delayConfig = true;
    try {
      batchConfigurator.run();
    } finally {
      delayConfig = false;
    }
    return Util.retry(this::applyConfig, retries);
  }

  /**
   * Delays sending an updated config to the motor until the end of the {@link Runnable}
   *
   * @param batchConfigurator What should be ran without sending the updated config
   * @implNote This is not thread safe!
   */
  public boolean batchConfig(Runnable batchConfigurator) {
    return batchConfig(batchConfigurator, DEFAULT_RETRIES);
  }

  public abstract boolean configFollow(Motor parent, boolean inverted);

  public abstract boolean configInverted(boolean inverted);

  /**
   * @param gearRatio The number of rotations of the motor that equals one output rotation
   */
  public abstract boolean configGearRatio(double gearRatio);

  /**
   * Converts everything to use meters instead of rotations
   *
   * @param linearRadius The distance between the rotor and the point the motor is moving linearly
   */
  public abstract boolean configLinearRadius(double linearRadius);

  protected abstract boolean configZero(double zero, double currentPosition);

  /**
   * @param zero When the motor is at this position, {@link #getPosition()} will return 0 (in
   *     rotations)
   */
  public boolean configAbsoluteZero(double zero) {
    double currentPosition = getPosition() - zero + this.zero;
    this.zero = zero;
    return configZero(zero, currentPosition);
  }

  /**
   * @param zero Change the zero so that {@link #getPosition()} will return currentPosition (in
   *     rotations)
   */
  public boolean configRelativeZero(double currentPosition) {
    zero += getPosition() - currentPosition;
    return configZero(zero, currentPosition);
  }

  /**
   * The error is the difference between the target position/velocity and the current
   * position/velocity. It is highly recommended that you also configure the i-zone on supporting
   * motors. Note that Phoenix 6 claims to automatically prevent integral windup, so this is not
   * available on the TalonFXMotor.
   *
   * @param p Multiplied by the error (volts per either rotations or rotations per second)
   * @param i Multiplied by the integral of the error (volts per either rotations times seconds or
   *     rotations)
   * @param d Multiplied by the derivative of the error (volts per either rotations per second or
   *     rotations per second^2)
   * @param slot The PID slot to set
   */
  public abstract boolean configPID(double p, double i, double d, int slot);

  /**
   * The error is the difference between the target position/velocity and the current
   * position/velocity. It is highly recommended that you also configure the i-zone on supporting
   * motors. Note that Phoenix 6 claims to automatically prevent integral windup, so this is not
   * available on the TalonFXMotor.
   *
   * @param p Multiplied by the error (volts per either rotations or rotations per second)
   * @param i Multiplied by the integral of the error (volts per either rotations times seconds or
   *     rotations)
   * @param d Multiplied by the derivative of the error (volts per either rotations per second or
   *     rotations per second^2)
   */
  public boolean configPID(double p, double i, double d) {
    return configPID(p, i, d, 0);
  }

  public abstract boolean configStatorCurrentLimit(double limit);

  /**
   * @param min In rotations
   * @param max In rotations
   */
  public abstract boolean configSoftLimits(double min, double max);

  public abstract boolean enableSoftLimits(boolean enabled);

  public abstract boolean configHardLimits(HardLimitType min, HardLimitType max);

  /**
   * @param s In volts
   * @param v In volts per (rotations per second)
   * @param a In volts per (rotations per second^2)
   * @param g In volts
   * @param gravityType
   * @param slot
   */
  public abstract boolean configFeedforward(
      double s, double v, double a, double g, GravityTypeValue gravityType, int slot);

  /**
   * @param s In volts
   * @param v In volts per (rotations per second)
   * @param a In volts per (rotations per second^2)
   * @param g In volts
   * @param gravityType
   */
  public boolean configFeedforward(
      double s, double v, double a, double g, GravityTypeValue gravityType) {
    return configFeedforward(s, v, a, g, gravityType, 0);
  }

  /**
   * @param s In volts
   * @param v In volts per (rotations per second)
   * @param a In volts per (rotations per second^2)
   * @param slot
   */
  public boolean configFeedforward(double s, double v, double a, int slot) {
    return configFeedforward(s, v, a, 0, GravityTypeValue.Elevator_Static, slot);
  }

  /**
   * @param s In volts
   * @param v In volts per (rotations per second)
   * @param a In volts per (rotations per second^2)
   */
  public boolean configFeedforward(double s, double v, double a) {
    return configFeedforward(s, v, a, 0);
  }

  /**
   * @param v In volts per (rotations per second)
   */
  public boolean configFeedforward(double v) {
    return configFeedforward(0, v, 0);
  }

  /**
   * @return Configures field oriented control on licensed CTRE motors.
   */
  public abstract boolean configFieldOrientedControl(boolean enabled);

  public boolean getFieldOrientedControlEnabled() {
    return false;
  }

  /**
   * @param lowerLimit After higherLimitTime has elapsed, this is the current limit
   * @param higherLimit A special current limit that only applies for higherLimitTime after
   *     lowerLimit is exceeded
   * @param higherLimitTime How long higherLimit should be the current limit before switching to
   *     lowerLimit
   */
  public abstract boolean configSupplyCurrentLimit(
      double lowerLimit, double higherLimit, double higherLimitTime);

  public SysIdRoutine createSysId(Subsystem subsystem) {
    return new SysIdRoutine(
        new SysIdRoutine.Config(
            null,
            null,
            null,
            state -> Logger.recordOutput(getName() + "/SysIDState", state.toString())),
        new SysIdRoutine.Mechanism(
            voltage -> {
              setPercent(voltage.in(Units.Volts) / Constants.NOMINAL_BATTERY_VOLTAGE);
              Logger.recordOutput(getName() + "/SysIDVoltage", voltage.in(Units.Volts));
            },
            null,
            subsystem));
  }

  /**
   * @param percent Range: [-1, 1]
   */
  public void setPercent(double percent) {
    if (!sStopped) {
      setPercentInternal(percent);
    }
  }

  public void setVoltage(double voltage) {
    if (!sStopped) {
      setVoltageInternal(voltage);
    }
  }

  /**
   * PID must be configured to use this method. Velocity may be discarded if it is unsupported by
   * the motor type.
   *
   * @param position In rotations
   * @param velocity In rotations per second
   * @param feedforward In volts
   * @param slot
   */
  public void setTargetPosition(double position, double velocity, double feedforward, int slot) {
    if (!sStopped) {
      setTargetPositionInternal(position, velocity, feedforward, slot);
    }
  }

  /**
   * PID must be configured to use this method. Velocity may be discarded if it is unsupported by
   * the motor type.
   *
   * @param position In rotations
   * @param velocity In rotations per second
   * @param feedforward In volts
   */
  public void setTargetPosition(double position, double velocity, double feedforward) {
    setTargetPosition(position, velocity, feedforward, 0);
  }

  /**
   * PID must be configured to use this method
   *
   * @param position In rotations
   * @param slot
   */
  public void setTargetPosition(double position, int slot) {
    setTargetPosition(position, 0, 0, slot);
  }

  /**
   * PID must be configured to use this method
   *
   * @param position In rotations
   */
  public void setTargetPosition(double position) {
    setTargetPosition(position, 0);
  }

  /**
   * PID must be configured to use this method. Acceleration may be discarded if it is unsupported
   * by the motor type.
   *
   * @param velocity In rotations per second
   * @param acceleration In rotations per second^2
   * @param feedforward In volts
   * @param slot
   */
  public void setTargetVelocity(
      double velocity, double acceleration, double feedforward, int slot) {
    if (!sStopped) {
      setTargetVelocityInternal(velocity, acceleration, feedforward, slot);
    }
  }

  /**
   * PID must be configured to use this method. Acceleration may be discarded if it is unsupported
   * by the motor type.
   *
   * @param velocity In rotations per second
   * @param acceleration In rotations per second^2
   * @param feedforward In volts
   */
  public void setTargetVelocity(double velocity, double acceleration, double feedforward) {
    setTargetVelocity(velocity, acceleration, feedforward, 0);
  }

  /**
   * PID must be configured to use this method
   *
   * @param velocity In rotations per second
   * @param slot
   */
  public void setTargetVelocity(double velocity, int slot) {
    setTargetVelocity(velocity, 0, 0, slot);
  }

  /**
   * PID must be configured to use this method
   *
   * @param velocity In rotations per second
   */
  public void setTargetVelocity(double velocity) {
    setTargetVelocity(velocity, 0);
  }

  /**
   * This will get reset to <code>disabledBrake</code>, <code>enabledBrake</code>, or <code>
   * sStoppedBrake</code> when any of those events occur
   *
   * @see #applyNeutralMode()
   * @see #applyNeutralMode(boolean)
   */
  public void setNeutralMode(boolean brake) {
    if (!sStopped) {
      if (RobotState.isDisabled() && coastMode) {
        brake = false;
      }

      // Setting the neutral mode is slow
      if (currentNeutralMode != null && currentNeutralMode == brake) {
        return;
      }
      currentNeutralMode = brake;
      setNeutralModeInternal(brake);
    }
  }

  /**
   * @see #setNeutralMode(boolean)
   * @see #applyNeutralMode(boolean)
   */
  public void applyNeutralMode() {
    if (!sStopped) {
      applyNeutralModeInternal();
    }
  }

  /**
   * This will get reset to <code>disabledBrake</code>, <code>enabledBrake</code>, or <code>
   * sStoppedBrake</code> when any of those events occur
   *
   * @see #setNeutralMode(boolean)
   * @see #applyNeutralMode()
   */
  public void applyNeutralMode(boolean brake) {
    setNeutralMode(brake);
    applyNeutralMode();
  }

  @Override
  public void onStart() {
    if (!sStopped) {
      setNeutralMode(enabledBrake);
      applyFollow();
    }
  }

  @Override
  public void onStop() {
    setNeutralMode(!coastMode && disabledBrake);
  }

  /**
   * This is for enabling coast mode via a button while the robot is disabled. Use {@link
   * #applyNeutralMode(boolean)} to set coast/brake directly.
   */
  public void setCoastModeButtonState(boolean coastMode) {
    this.coastMode = coastMode;
    if (RobotState.isDisabled()) {
      setNeutralMode(!coastMode && disabledBrake);
    }
  }

  @Override
  public void onSStop(boolean robotEnabled) {
    if (sStopped) {
      return;
    }
    sStopped = true;
    currentNeutralMode = sStoppedBrake;
    setNeutralModeInternal(sStoppedBrake);
    applyNeutralModeInternal();
    failedConfigAlert.set(false);
  }

  @Override
  public void onSRestart(boolean robotEnabled) {
    if (!sStopped) {
      return;
    }
    sStopped = false;
    setNeutralMode(robotEnabled ? enabledBrake : (!coastMode && disabledBrake));
    applyFollow();
    failedConfigAlert.set(failedConfig);
  }

  public boolean isSStopped() {
    return sStopped;
  }

  protected abstract void setPercentInternal(double percent);

  protected abstract void setVoltageInternal(double voltage);

  protected abstract void setTargetPositionInternal(
      double position, double velocity, double feedforward, int slot);

  protected abstract void setTargetVelocityInternal(
      double velocity, double acceleration, double feedforward, int slot);

  protected abstract void setNeutralModeInternal(boolean brake);

  protected abstract void applyNeutralModeInternal();

  /** In rotations */
  public abstract double getPosition();

  /** In rotations per second */
  public abstract double getVelocity();

  /**
   * @return The current running through the motor, regardless of direction
   */
  public abstract double getStatorCurrent();

  /**
   * @return Position timestamp from the motor in FPGA time.
   */
  public abstract double getPositionTimestamp();
}
