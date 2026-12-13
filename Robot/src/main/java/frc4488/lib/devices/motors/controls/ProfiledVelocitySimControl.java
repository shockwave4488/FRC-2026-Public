package frc4488.lib.devices.motors.controls;

import static frc4488.robot.constants.Constants.TAU;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile;
import frc4488.robot.constants.Constants;
import java.util.Objects;

public class ProfiledVelocitySimControl implements SimControl {

  private final TrapezoidProfile.State goal;
  private final double feedforward;
  private final int slot;
  private TrapezoidProfile.State setpoint;

  public ProfiledVelocitySimControl(
      double targetVel, double targetAccel, double feedforward, int slot) {
    this.goal = new TrapezoidProfile.State(targetVel / TAU, targetAccel / TAU);
    this.feedforward = feedforward;
    this.slot = slot;
  }

  @Override
  public double calcVoltage(
      DCMotor motor,
      double pos,
      double vel,
      PIDController[] pid,
      Feedforward[] feedforward,
      TrapezoidProfile posProfile,
      TrapezoidProfile velProfile) {
    if (setpoint == null) {
      setpoint = new TrapezoidProfile.State(vel / TAU, 0);
    }
    setpoint = velProfile.calculate(Constants.ROBOT_LOOP_SECONDS, setpoint, goal);
    return new VelocitySimControl(
            setpoint.position * TAU, setpoint.velocity * TAU, this.feedforward, slot)
        .calcVoltage(motor, pos, vel, pid, feedforward, posProfile, velProfile);
  }

  @Override
  public void resetPID() {
    setpoint = null;
  }

  @Override
  public boolean equals(Object obj) {
    if (obj instanceof ProfiledVelocitySimControl control) {
      return (control.goal.equals(goal)
          && control.feedforward == feedforward
          && control.slot == slot);
    }
    return false;
  }

  @Override
  public int hashCode() {
    return Objects.hash(goal, slot, feedforward);
  }
}
