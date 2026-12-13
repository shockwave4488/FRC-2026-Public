package frc4488.lib.hardwareio;

import org.wpilib.hardware.discrete.DigitalInput;

public class DigitalInputsIOReal extends DigitalInputsIO {
  private final DigitalInput digitalInput;

  public DigitalInputsIOReal(int id, String name) {
    super(name);
    digitalInput = new DigitalInput(id);
  }

  @Override
  public void updateInputs() {
    inputs.value = digitalInput.get();
    super.updateInputs();
  }
}
