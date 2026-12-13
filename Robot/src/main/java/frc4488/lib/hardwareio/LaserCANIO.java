package frc4488.lib.hardwareio;

import frc4488.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;

public abstract class LaserCANIO implements GenericIO {
  protected final LaserCANIOInputsAutoLogged inputs;
  private final String name;

  public LaserCANIO(String name) {
    this.name = name;
    inputs = new LaserCANIOInputsAutoLogged();
  }

  public void updateInputs() {
    Logger.processInputs(name, inputs);
  }

  public int getDistance() {
    return inputs.distance;
  }

  public static LaserCANIO create(int port, String name) {
    if (Constants.IS_REPLAY) {
      return new LaserCANIOReplay(name);
    } else {
      return new LaserCANIOReal(port, name);
    }
  }
}
