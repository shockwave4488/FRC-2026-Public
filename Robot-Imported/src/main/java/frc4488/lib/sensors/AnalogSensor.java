package frc4488.lib.sensors;

import org.wpilib.hardware.hal.SimDevice;
import org.wpilib.hardware.discrete.AnalogInput;

public class AnalogSensor {

  private AnalogInput analog;

  public AnalogSensor(int port) {
    analog = new AnalogInput(port);
  }

  public int getValue() {
    return analog.getValue();
  }

  public int getAverageValue() {
    return analog.getAverageValue();
  }

  public double getVoltage() {
    return analog.getVoltage();
  }

  public double getAverageVoltage() {
    return analog.getAverageVoltage();
  }

  public void setAccumulatorCenter(int center) {
    analog.setAccumulatorCenter(center);
  }

  public void setAccumulatorDeadband(int deadband) {
    analog.setAccumulatorDeadband(deadband);
  }

  public void setAccumulatorInitialValue(long initialValue) {
    analog.setAccumulatorInitialValue(initialValue);
  }

  public void setAverageBits(int bits) {
    analog.setAverageBits(bits);
  }

  public void setOversampleBits(int bits) {
    analog.setOversampleBits(bits);
  }

  public void setSimDevice(SimDevice device) {
    analog.setSimDevice(device);
  }
}
