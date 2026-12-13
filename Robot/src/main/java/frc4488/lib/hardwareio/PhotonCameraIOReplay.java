package frc4488.lib.hardwareio;

import org.photonvision.common.hardware.VisionLEDMode;

public class PhotonCameraIOReplay extends PhotonCameraIO {

  public PhotonCameraIOReplay(String name) {
    super(name);
  }

  @Override
  public void setPipelineIndex(int index) {}

  @Override
  public void setLED(VisionLEDMode mode) {}

  @Override
  public void takeSnapshot() {}
}
