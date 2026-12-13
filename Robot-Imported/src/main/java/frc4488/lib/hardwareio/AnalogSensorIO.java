package frc4488.lib.hardwareio;

import frc4488.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;

public abstract class AnalogSensorIO implements GenericIO {
  private final String name;
  protected final AnalogSensorIOInputsAutoLogged inputs;

  public AnalogSensorIO(String name) {
    this.name = name;
    inputs = new AnalogSensorIOInputsAutoLogged();
  }

  public int get() {
    return inputs.value;
  }

  public void updateInputs() {
    Logger.processInputs(name, inputs);
  }

  public static AnalogSensorIO create(int port, String name) {
    if (Constants.IS_REPLAY) {
      return new AnalogSensorIOReplay(name);
    } else {
      return new AnalogSensorIOReal(port, name);
    }
  }
}
