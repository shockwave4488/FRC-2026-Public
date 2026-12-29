package frc4488.lib.devices.motors.controls;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

public record NeutralSimControl(boolean brake) implements SimControl {

  @Override
  public double calcVoltage(
      DCMotor motor,
      double pos,
      double vel,
      PIDController[] pid,
      Feedforward[] feedforward,
      TrapezoidProfile posProfile,
      TrapezoidProfile velProfile) {
    if (brake) {
      return 0;
    }
    return motor.getVoltage(0, vel);
  }
}
