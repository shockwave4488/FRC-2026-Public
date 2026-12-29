package frc4488.lib.hardwareio;

import frc4488.lib.sensors.AnalogSensor;

public class AnalogSensorIOReal extends AnalogSensorIO {
  private final AnalogSensor analogSensor;

  public AnalogSensorIOReal(int port, String name) {
    super(name);
    analogSensor = new AnalogSensor(port);
  }

  @Override
  public void updateInputs() {
    inputs.value = analogSensor.getValue();
    super.updateInputs();
  }
}
