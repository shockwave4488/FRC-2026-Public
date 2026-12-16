package frc4488.lib.devices.motors.controls;

public interface Feedforward {
  public static Feedforward forElevator(double s, double v, double a, double g) {
    return (pos, vel, accel) -> s * Math.signum(vel) + g + v * vel + a * accel;
  }

  public static Feedforward forArm(double s, double v, double a, double g) {
    return (pos, vel, accel) -> s * Math.signum(vel) + g * Math.cos(pos) + v * vel + a * accel;
  }

  public double calculate(double pos, double vel, double accel);
}
