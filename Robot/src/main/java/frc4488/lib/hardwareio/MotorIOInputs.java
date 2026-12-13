package frc4488.lib.hardwareio;

import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class MotorIOInputs {
  public double position;
  public double velocity;
  public double statorCurrent;
  public boolean forwardLimitSwitch;
  public boolean reverseLimitSwitch;
}
