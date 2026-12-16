package frc4488.lib.hardwareio;

import org.photonvision.PhotonCamera;
import org.photonvision.common.hardware.VisionLEDMode;

public class PhotonCameraIOReal extends PhotonCameraIO {

  private final PhotonCamera camera;

  public PhotonCameraIOReal(String name) {
    super(name);
    this.camera = new PhotonCamera(name);
  }

  @Override
  public void updateInputs() {
    inputs.pipelineIndex = camera.getPipelineIndex();
    inputs.setAllUnreadResults(camera.getAllUnreadResults());
    super.updateInputs();
  }

  @Override
  public void setPipelineIndex(int index) {
    camera.setPipelineIndex(index);
  }

  @Override
  public void setLED(VisionLEDMode mode) {
    camera.setLED(mode);
  }

  @Override
  public void takeSnapshot() {
    camera.takeOutputSnapshot();
  }
}
