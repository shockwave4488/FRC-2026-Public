package frc4488.lib.hardwareio;

import frc4488.robot.constants.Constants;
import java.util.List;
import org.littletonrobotics.junction.Logger;
import org.photonvision.common.hardware.VisionLEDMode;
import org.photonvision.targeting.PhotonPipelineResult;

public abstract class PhotonCameraIO implements GenericIO {

  private final String name;
  protected final PhotonCameraIOInputsAutoLogged inputs;

  public PhotonCameraIO(String name) {
    this.name = name;
    inputs = new PhotonCameraIOInputsAutoLogged();
  }

  @Override
  public void updateInputs() {
    Logger.processInputs(name, inputs);
  }

  public int getPipelineIndex() {
    return inputs.pipelineIndex;
  }

  public List<PhotonPipelineResult> getAllUnreadResults() {
    return inputs.getAllUnreadResults();
  }

  public abstract void setPipelineIndex(int index);

  public abstract void setLED(VisionLEDMode mode);

  public abstract void takeSnapshot();

  public static PhotonCameraIO create(String name) {
    if (Constants.IS_REPLAY) {
      return new PhotonCameraIOReplay(name);
    } else {
      return new PhotonCameraIOReal(name);
    }
  }
}
