package frc4488.lib.hardwareio;

import java.util.ArrayList;
import java.util.List;
import org.littletonrobotics.junction.AutoLog;
import org.photonvision.targeting.PhotonPipelineResult;

@AutoLog
public class PhotonCameraIOInputs {
  public int pipelineIndex;
  protected int numUnreadResults;
  protected PhotonPipelineResult unreadResult0 = new PhotonPipelineResult();
  protected PhotonPipelineResult unreadResult1 = new PhotonPipelineResult();
  protected PhotonPipelineResult unreadResult2 = new PhotonPipelineResult();
  protected PhotonPipelineResult unreadResult3 = new PhotonPipelineResult();
  protected PhotonPipelineResult unreadResult4 = new PhotonPipelineResult();
  protected PhotonPipelineResult unreadResult5 = new PhotonPipelineResult();
  protected PhotonPipelineResult unreadResult6 = new PhotonPipelineResult();
  protected PhotonPipelineResult unreadResult7 = new PhotonPipelineResult();
  protected PhotonPipelineResult unreadResult8 = new PhotonPipelineResult();
  protected PhotonPipelineResult unreadResult9 = new PhotonPipelineResult();

  public void setAllUnreadResults(List<PhotonPipelineResult> results) {
    if (results.size() > 10) {
      results.subList(0, results.size() - 10).clear();
    }
    numUnreadResults = results.size();
    if (numUnreadResults > 0) {
      unreadResult0 = results.get(0);
    }
    if (numUnreadResults > 1) {
      unreadResult1 = results.get(1);
    }
    if (numUnreadResults > 2) {
      unreadResult2 = results.get(2);
    }
    if (numUnreadResults > 3) {
      unreadResult3 = results.get(3);
    }
    if (numUnreadResults > 4) {
      unreadResult4 = results.get(4);
    }
    if (numUnreadResults > 5) {
      unreadResult5 = results.get(5);
    }
    if (numUnreadResults > 6) {
      unreadResult6 = results.get(6);
    }
    if (numUnreadResults > 7) {
      unreadResult7 = results.get(7);
    }
    if (numUnreadResults > 8) {
      unreadResult8 = results.get(8);
    }
    if (numUnreadResults > 9) {
      unreadResult9 = results.get(9);
    }
  }

  public List<PhotonPipelineResult> getAllUnreadResults() {
    List<PhotonPipelineResult> output = new ArrayList<>();
    if (numUnreadResults > 0) {
      output.add(unreadResult0);
    }
    if (numUnreadResults > 1) {
      output.add(unreadResult1);
    }
    if (numUnreadResults > 2) {
      output.add(unreadResult2);
    }
    if (numUnreadResults > 3) {
      output.add(unreadResult3);
    }
    if (numUnreadResults > 4) {
      output.add(unreadResult4);
    }
    if (numUnreadResults > 5) {
      output.add(unreadResult5);
    }
    if (numUnreadResults > 6) {
      output.add(unreadResult6);
    }
    if (numUnreadResults > 7) {
      output.add(unreadResult7);
    }
    if (numUnreadResults > 8) {
      output.add(unreadResult8);
    }
    if (numUnreadResults > 9) {
      output.add(unreadResult9);
    }
    return output;
  }
}
