package frc4488.lib.hardwareio;

import frc4488.lib.sensors.LaserCAN;

public class LaserCANIOReal extends LaserCANIO {
  private final LaserCAN laserCAN;

  public LaserCANIOReal(int port, String name) {
    super(name);
    laserCAN = new LaserCAN(port);
  }

  @Override
  public void updateInputs() {
    inputs.distance = laserCAN.getDistance();
    super.updateInputs();
  }
}
