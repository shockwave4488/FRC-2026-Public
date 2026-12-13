package frc4488.lib.devices.motors.controls;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.TrapezoidProfile;

public record VelocitySimControl(double targetVel, double targetAccel, double feedforward, int slot)
    implements SimControl {

  @Override
  public double calcVoltage(
      DCMotor motor,
      double pos,
      double vel,
      PIDController[] pid,
      Feedforward[] feedforward,
      TrapezoidProfile posProfile,
      TrapezoidProfile velProfile) {
    return pid[slot].calculate(vel, targetVel)
        + feedforward[slot].calculate(pos, targetVel, targetAccel)
        + this.feedforward;
  }
}
