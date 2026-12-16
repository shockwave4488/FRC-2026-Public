package frc4488.lib.devices.motors.controls;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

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
