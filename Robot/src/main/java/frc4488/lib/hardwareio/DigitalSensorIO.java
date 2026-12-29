package frc4488.lib.hardwareio;

import frc4488.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;

public abstract class DigitalSensorIO implements GenericIO {
  private final String name;
  protected final DigitalSensorIOInputsAutoLogged inputs;

  public DigitalSensorIO(String name) {
    this.name = name;
    inputs = new DigitalSensorIOInputsAutoLogged();
  }

  public boolean get() {
    return inputs.value;
  }

  public void updateInputs() {
    Logger.processInputs(name, inputs);
  }

  public static DigitalSensorIO create(int port, boolean inverted, String name) {
    if (Constants.IS_REPLAY) {
      return new DigitalSensorIOReplay(name);
    } else {
      return new DigitalSensorIOReal(port, inverted, name);
    }
  }

  public static DigitalSensorIO createHallEffectSensor(int port, String name) {
    return create(port, true, name);
  }

  public static DigitalSensorIO createBeamBreakSensor(int port, String name) {
    return create(port, false, name);
  }
}
