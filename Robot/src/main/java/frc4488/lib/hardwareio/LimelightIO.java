package frc4488.lib.hardwareio;

import edu.wpi.first.networktables.NetworkTable;
import frc4488.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;

public abstract class LimelightIO implements GenericIO {
  private final String name;
  protected final LimelightIOInputsAutoLogged inputs;

  public LimelightIO(String name) {
    this.name = name;
    inputs = new LimelightIOInputsAutoLogged();
  }

  @Override
  public void updateInputs() {
    Logger.processInputs(name, inputs);
  }

  public double getX() {
    return inputs.x;
  }

  public double getY() {
    return inputs.y;
  }

  public double getArea() {
    return inputs.area;
  }

  public double getSkew() {
    return inputs.skew;
  }

  public double getAmbiguity() {
    return inputs.ambiguity;
  }

  public double getHasTarget() {
    return inputs.hasTarget;
  }

  public double getCurrentPipe() {
    return inputs.currentPipe;
  }

  public double getLastHeartbeatUpdate() {
    return inputs.lastHeartbeatUpdate;
  }

  public int getID() {
    return inputs.id;
  }

  public double[] getCamtran() {
    return inputs.camtran;
  }

  public void setHeartbeatUpdate(double value) {}

  public static LimelightIO create(String name, NetworkTable table) {
    if (Constants.IS_REPLAY) {
      return new LimelightIOReplay(name);
    } else {
      return new LimelightIOReal(name, table);
    }
  }
}
