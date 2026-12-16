package frc4488.lib.hardwareio;

import frc4488.lib.logging.NTLevel;
import org.littletonrobotics.junction.AutoLog;

@AutoLog
public class TalonFXIOInputs extends MotorIOInputs {
  protected String _type = getClass().getName();
  @NTLevel public double positionTimestamp;
  @NTLevel public double velocityTimestamp;
  @NTLevel public double supplyCurrent;
  @NTLevel public double torqueCurrent;
  @NTLevel public double supplyVoltage;
  public double torqueVoltage;
}
