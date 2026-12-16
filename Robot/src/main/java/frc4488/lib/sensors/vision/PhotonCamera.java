package frc4488.lib.sensors.vision;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc4488.lib.dashboard.gui.CameraWidget;
import frc4488.lib.hardwareio.PhotonCameraIO;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.misc.Timed;
import frc4488.lib.sensors.vision.VisionCameras.AprilTagCamera;
import frc4488.lib.sensors.vision.VisionTargets.AprilTagPhotonTarget;
import frc4488.lib.sensors.vision.VisionTargets.PhotonTarget;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.stream.Stream;
import org.photonvision.PhotonUtils;
import org.photonvision.common.hardware.VisionLEDMode;
import org.photonvision.targeting.PhotonPipelineResult;
import org.photonvision.targeting.PhotonTrackedTarget;

public class PhotonCamera extends CameraSubsystem implements AprilTagCamera {
  private final PhotonCameraIO camera;
  private final int streamPort;
  private List<PhotonPipelineResult> latestResults;
  private PhotonPipelineResult latestResult = new PhotonPipelineResult();
  private AprilTagPhotonTarget bestAprilTagTarget;
  private final AprilTagFieldLayout aprilTagFieldLayout;
  private static final double MAX_AMBIGUITY = 0.2; // recommended number from photonvision docs

  public PhotonCamera(
      String name,
      int ipEnding,
      int streamPort,
      CameraPositionConstants cameraConsts,
      AprilTagFieldLayout aprilTagFieldLayout) {
    super(name, ipEnding, cameraConsts);

    this.camera = PhotonCameraIO.create(name);
    this.streamPort = streamPort;
    this.aprilTagFieldLayout = aprilTagFieldLayout;

    registerIO(camera);
  }

  @Override
  public boolean hasTargets() {
    return latestResult.hasTargets();
  }

  @Override
  public Optional<? extends PhotonTarget> getBestTarget() {
    return getBestAprilTagTarget();
  }

  @Override
  public List<? extends PhotonTarget> getTargets() {
    return latestResult.getTargets().stream().map(target -> new PhotonTarget(target)).toList();
  }

  private Stream<PhotonTrackedTarget> getAprilTagPhotonTargets() {
    return latestResult.getTargets().stream().filter(target -> target.getFiducialId() != -1);
  }

  @Override
  public Optional<AprilTagPhotonTarget> getBestAprilTagTarget() {
    if (bestAprilTagTarget == null && hasTargets()) {
      Optional<AprilTagPhotonTarget> optionalTarget =
          getAprilTagPhotonTargets()
              .filter(
                  target ->
                      target.getPoseAmbiguity() < MAX_AMBIGUITY
                          && target.getPoseAmbiguity()
                              != -1) // check if the pose isnt ambiguous and doesnt have an invalid
              // ambiguity
              .findFirst()
              .map(target -> new AprilTagPhotonTarget(target));
      bestAprilTagTarget = optionalTarget.orElse(null);
    }
    return Optional.ofNullable(bestAprilTagTarget);
  }

  @Override
  public List<AprilTagPhotonTarget> getAprilTagTargets() {
    return getAprilTagPhotonTargets().map(target -> new AprilTagPhotonTarget(target)).toList();
  }

  @Override
  public int getRunningPipeline() {
    return camera.getPipelineIndex();
  }

  @Override
  public void setPipeline(int index) {
    camera.setPipelineIndex(index);
  }

  @Override
  public void setLED(VisionLEDMode mode) {
    camera.setLED(mode);
  }

  @Override
  public void takeSnapshot() {
    camera.takeSnapshot();
  }

  public List<Integer> getAprilTagTargetIds() {
    List<Integer> aprilTagIDs = new ArrayList<>();

    for (PhotonTrackedTarget target : latestResult.getTargets()) {
      aprilTagIDs.add(target.getFiducialId());
    }
    return aprilTagIDs;
  }

  public Optional<Timed<Pose3d>> getRobotPose() {
    aprilTagFieldLayout.setOrigin(
        DriverStation.getAlliance().map(alliance -> alliance == Alliance.Red).orElse(false)
            ? AprilTagFieldLayout.OriginPosition.kRedAllianceWallRightSide
            : AprilTagFieldLayout.OriginPosition.kBlueAllianceWallRightSide);

    Optional<AprilTagPhotonTarget> bestTarget = getBestAprilTagTarget();
    Optional<Pose3d> bestTagPose =
        bestTarget.isPresent()
            ? aprilTagFieldLayout.getTagPose(bestTarget.get().getId())
            : Optional.empty();

    // Calculate robot's field relative pose
    if (bestTagPose.isPresent()) {
      Pose3d robotPose =
          PhotonUtils.estimateFieldToRobotAprilTag(
              bestTarget.get().getCameraToTarget(),
              bestTagPose.get(),
              cameraConsts.robotCenterToCamera.inverse());
      return Optional.of(
          new Timed<>(
              latestResult.getTimestampSeconds(),
              robotPose)); // Wrap the Pose3D with the timestamp of the of the latest result
    }

    return Optional.empty();
  }

  private void getLatestResults() {
    latestResults = camera.getAllUnreadResults();
    if (!latestResults.isEmpty()) {
      latestResult = latestResults.get(latestResults.size() - 1);
    }
  }

  @Override
  public void periodic() {
    super.periodic();
    getLatestResults();
    bestAprilTagTarget = null;
  }

  @Override
  public void updateSmartDashboard() {
    super.updateSmartDashboard();
    putDashboardPrints();
    LeveledSmartDashboard.HIGH.putBoolean("PhotonVision/" + name + "/hasTargets", hasTargets());
    LeveledSmartDashboard.INFO.putNumber(
        "PhotonVision/" + name + "/latestResultTimestampSeconds",
        latestResult.getTimestampSeconds());
  }

  @Override
  public CameraWidget createWidget() {
    return CameraWidget.forPhotonCamera(ipEnding, streamPort);
  }
}
