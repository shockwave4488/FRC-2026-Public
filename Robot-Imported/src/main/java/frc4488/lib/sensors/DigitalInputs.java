package frc4488.lib.sensors;

import org.wpilib.hardware.discrete.DigitalInput;

public class DigitalInputs {

  private DigitalInput digital;
  private boolean inverted;

  public DigitalInputs(int port, boolean inverted) {
    this.inverted = inverted;

    digital = new DigitalInput(port);
  }

  public boolean get() {
    return digital.get() ^ inverted;
  }
}
