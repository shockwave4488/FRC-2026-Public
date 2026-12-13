package frc4488.lib.devices.motors.controls;

import org.wpilib.math.controller.PIDController;
import org.wpilib.math.system.DCMotor;
import org.wpilib.math.trajectory.TrapezoidProfile;

public record PositionSimControl(double targetPos, double targetVel, double feedforward, int slot)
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
    return pid[slot].calculate(pos, targetPos)
        + feedforward[slot].calculate(targetPos, targetVel, 0)
        + this.feedforward;
  }
}
