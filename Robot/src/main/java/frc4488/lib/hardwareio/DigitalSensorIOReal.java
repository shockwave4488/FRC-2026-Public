package frc4488.lib.hardwareio;

import frc4488.lib.sensors.DigitalSensor;

public class DigitalSensorIOReal extends DigitalSensorIO {
  private final DigitalSensor digitalSensor;

  public DigitalSensorIOReal(int port, boolean inverted, String name) {
    super(name);
    digitalSensor = new DigitalSensor(port, inverted);
  }

  @Override
  public void updateInputs() {
    inputs.value = digitalSensor.get();
    super.updateInputs();
  }
}
