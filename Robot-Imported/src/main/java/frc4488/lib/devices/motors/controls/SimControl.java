package frc4488.lib.devices.motors.controls;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.TrapezoidProfile;

public interface SimControl {
  /**
   * @param motor
   * @param pos In RADIANS
   * @param vel In RADIANS per second
   * @param pid In RADIANS
   * @param feedforward In RADIANS
   * @param posProfile In rotations
   * @param velProfile In rotations
   */
  public double calcVoltage(
      DCMotor motor,
      double pos,
      double vel,
      PIDController[] pid,
      Feedforward[] feedforward,
      TrapezoidProfile posProfile,
      TrapezoidProfile velProfile);

  public default void resetPID() {}
}
