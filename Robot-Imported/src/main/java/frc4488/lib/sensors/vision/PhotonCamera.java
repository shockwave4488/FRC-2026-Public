package frc4488.lib.sensors.vision;

import org.wpilib.fields.Field;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import frc4488.lib.dashboard.gui.CameraWidget;
import frc4488.lib.hardwareio.PhotonCameraIO;
import frc4488.robot.subsystems.drive.SwerveDrive;
import java.util.List;
import java.util.Optional;
import org.photonvision.EstimatedRobotPose;
import org.photonvision.PhotonPoseEstimator;
import org.photonvision.targeting.PhotonPipelineResult;

public class PhotonCamera extends AprilTagCamera {
  private final PhotonCameraIO camera;
  private final int streamPort;
  private List<PhotonPipelineResult> latestResults;
  private PhotonPipelineResult latestResult = new PhotonPipelineResult();
  private final PhotonPoseEstimator photonEstimator;

  public PhotonCamera(
      String name,
      int ipEnding,
      int streamPort,
      CameraPositionConstants cameraConsts,
      Field field) {
    super(name, ipEnding, cameraConsts);

    this.camera = PhotonCameraIO.create(name);
    this.streamPort = streamPort;
    photonEstimator =
        new PhotonPoseEstimator(field, cameraConstants.robotCenterToCamera);

    registerIO(camera);
  }

  private void getLatestResults() {
    latestResults = camera.getAllUnreadResults();
    if (!latestResults.isEmpty()) {
      latestResult = latestResults.get(latestResults.size() - 1);
    }
  }

  @Override
  public Optional<PoseEstimate> getRobotPose(SwerveDrive swerve) {
    photonEstimator.addHeadingData(swerve.getInputTimestamp(), swerve.getHeading());
    getLatestResults();

    latestResult.targets.stream().map(tag -> tag.fiducialId).forEach(swerve.visibleTagIDs::add);

    if (latestResult.hasTargets()) {
      Optional<EstimatedRobotPose> estimate;

      estimate = photonEstimator.estimateCoprocMultiTagPose(latestResult);
      if (estimate.isEmpty()) {
        estimate = photonEstimator.estimatePnpDistanceTrigSolvePose(latestResult);
      }

      double bestTagDist =
          latestResult.getBestTarget().getBestCameraToTarget().getTranslation().getNorm();
      double std = BASE_STANDARD_ESIMATION_DEVIATION * bestTagDist / latestResult.targets.size();
      Matrix<N3, N1> standardDeviations = VecBuilder.fill(std, std, 1000000);

      return Optional.of(
          new PoseEstimate(
              estimate.get().estimatedPose.toPose2d(),
              estimate.get().timestampSeconds,
              standardDeviations));
    }
    return Optional.empty();
  }

  public CameraWidget createWidget() {
    return CameraWidget.forPhotonCamera(ipEnding, streamPort);
  }

  @Override
  public void zeroSensors() {}
}
