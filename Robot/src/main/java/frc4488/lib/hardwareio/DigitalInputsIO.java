package frc4488.lib.hardwareio;

import frc4488.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;

public abstract class DigitalInputsIO implements GenericIO {
  private final String name;
  protected final DigitalInputsIOInputsAutoLogged inputs;

  public DigitalInputsIO(String name) {
    this.name = name;
    inputs = new DigitalInputsIOInputsAutoLogged();
  }

  public boolean get() {
    return inputs.value;
  }

  public void updateInputs() {
    Logger.processInputs(name, inputs);
  }

  public static DigitalInputsIO create(int id, String name) {
    if (Constants.IS_REPLAY) {
      return new DigitalInputsIOReplay(name);
    } else {
      return new DigitalInputsIOReal(id, name);
    }
  }
}
