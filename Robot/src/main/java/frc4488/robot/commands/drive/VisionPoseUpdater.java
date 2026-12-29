package frc4488.robot.commands.drive;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.smartdashboard.FieldObject2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.misc.Timed;
import frc4488.lib.sensors.vision.Limelight;
import frc4488.lib.sensors.vision.PhotonCamera;
import frc4488.robot.subsystems.drive.SwerveDrive;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;
import java.util.function.Consumer;
import java.util.stream.Collectors;

public class VisionPoseUpdater extends Command {

  private static final double FILTER_MAX_DISTANCE = 3.5;
  private static final double DISTANCE_STD_DEV = 0.1;
  private static final double ANGLE_STD_DEV = 1000000;
  private static final double STD_DEV_SCALING_DISTANCE = 0.1;

  private static record PoseReference(Timed<Pose2d> robotPose, List<Pose2d> refPoses) {}

  public static Command createForLimelights(
      SwerveDrive swerve, Limelight[] cameras, AprilTagFieldLayout layout) {
    return new VisionPoseUpdater(
            swerve,
            (poseHolder) -> {
              for (Limelight camera : cameras) {
                List<Integer> tags = camera.getAprilTagTargetIds();
                if (tags.isEmpty() || !camera.hasTargets() || camera.isFrozen()) {
                  continue;
                }
                if (camera
                    .getBestAprilTagTarget()
                    .map(
                        target ->
                            target
                                    .getCameraToTarget()
                                    .getTranslation()
                                    .getDistance(Translation3d.kZero)
                                > FILTER_MAX_DISTANCE)
                    .orElse(true)) {
                  continue;
                }
                // Convert the visible tags to the poses of those tags, to be shown on the field
                // image
                List<Pose2d> tagPoses =
                    tags.stream()
                        .map(tag -> layout.getTagPose(tag))
                        .filter(Optional::isPresent)
                        .map(pose -> pose.get().toPose2d())
                        .toList();
                // Combine the robot pose, visible tag poses, and timestamp together and add it to
                // the
                // list of robot pose estimates
                if (!camera.isFrozen()) {
                  Timed<Pose3d> robotPose = camera.getRobotPose();
                  poseHolder.add(
                      new PoseReference(
                          new Timed<>(robotPose.time(), robotPose.value().toPose2d()), tagPoses));
                }
              }
            },
            (distanceHolder) -> {
              for (Limelight camera : cameras) {
                List<Integer> tags = camera.getAprilTagTargetIds();
                if (tags.isEmpty() || !camera.hasTargets() || camera.isFrozen()) {
                  continue;
                }
                if (camera
                    .getBestAprilTagTarget()
                    .map(
                        target ->
                            target
                                    .getCameraToTarget()
                                    .getTranslation()
                                    .getDistance(Translation3d.kZero)
                                > FILTER_MAX_DISTANCE)
                    .orElse(true)) {
                  continue;
                }
                if (!camera.isFrozen()) {
                  double tagDistance =
                      camera
                          .getBestAprilTagTarget()
                          .get()
                          .getCameraToTarget()
                          .getTranslation()
                          .getDistance(Translation3d.kZero);
                  distanceHolder.add(tagDistance);
                }
              }
            })
        .withName("LimelightPoseUpdater");
  }

  public static Command createForLimelight(
      SwerveDrive swerve, Limelight camera, AprilTagFieldLayout layout) {
    return createForLimelights(swerve, new Limelight[] {camera}, layout);
  }

  public static Command createForPhotonCameras(
      SwerveDrive swerve, PhotonCamera[] cameras, AprilTagFieldLayout layout) {
    return new VisionPoseUpdater(
            swerve,
            (poseHolder) -> {
              for (PhotonCamera camera : cameras) {
                List<Integer> tags = camera.getAprilTagTargetIds();
                if (tags.isEmpty()) {
                  continue;
                }
                if (camera
                    .getBestAprilTagTarget()
                    .map(
                        target ->
                            target
                                    .getCameraToTarget()
                                    .getTranslation()
                                    .getDistance(Translation3d.kZero)
                                > FILTER_MAX_DISTANCE)
                    .orElse(true)) {
                  continue;
                }
                // Convert the visible tags to the poses of those tags, to be shown on the field
                // image
                List<Pose2d> tagPoses =
                    tags.stream()
                        .map(tag -> layout.getTagPose(tag))
                        .filter(Optional::isPresent)
                        .map(pose -> pose.get().toPose2d())
                        .toList();
                // Combine the robot pose, visible tag poses, and timestamp together and add it to
                // the
                // list of robot pose estimates
                Optional<Timed<Pose3d>> robotPose = camera.getRobotPose();
                if (robotPose.isPresent()) {
                  poseHolder.add(
                      new PoseReference(robotPose.get().map(Pose3d::toPose2d), tagPoses));
                }
              }
            },
            (distanceHolder) -> {
              for (PhotonCamera camera : cameras) {
                List<Integer> tags = camera.getAprilTagTargetIds();
                if (tags.isEmpty()) {
                  continue;
                }
                if (camera
                    .getBestAprilTagTarget()
                    .map(
                        target ->
                            target
                                    .getCameraToTarget()
                                    .getTranslation()
                                    .getDistance(Translation3d.kZero)
                                > FILTER_MAX_DISTANCE)
                    .orElse(true)) {
                  continue;
                }
                double tagDistance =
                    camera
                        .getBestAprilTagTarget()
                        .get()
                        .getCameraToTarget()
                        .getTranslation()
                        .getDistance(Translation3d.kZero);
                distanceHolder.add(tagDistance);
              }
            })
        .withName("PhotonPoseUpdater");
  }

  public static Command createForPhotonCameras(
      SwerveDrive swerve, PhotonCamera camera, AprilTagFieldLayout layout) {
    return createForPhotonCameras(swerve, new PhotonCamera[] {camera}, layout);
  }

  private final SwerveDrive swerve;
  private final Consumer<List<PoseReference>> poseSupplier;
  private final List<PoseReference> poseHolder;
  private final Consumer<List<Double>> distanceSupplier;
  private final List<Double> distanceHolder;
  private final List<FieldObject2d> fieldObjects;
  private int ticksSinceUpdate;

  private VisionPoseUpdater(
      SwerveDrive swerve,
      Consumer<List<PoseReference>> poseSupplier,
      Consumer<List<Double>> distanceSupplier) {
    this.swerve = swerve;
    this.poseSupplier = poseSupplier;
    this.distanceSupplier = distanceSupplier;
    this.poseHolder = new ArrayList<>();
    this.distanceHolder = new ArrayList<>();
    this.fieldObjects = new ArrayList<>();
  }

  @Override
  public void execute() {
    poseHolder.clear();
    poseSupplier.accept(poseHolder);
    distanceHolder.clear();
    distanceSupplier.accept(distanceHolder);
    swerve.consumeVisionEstimates(
        poseHolder.stream().map(PoseReference::robotPose).toList(),
        distanceHolder.stream()
            .map(
                distance ->
                    VecBuilder.fill(
                        DISTANCE_STD_DEV * (distance / STD_DEV_SCALING_DISTANCE),
                        DISTANCE_STD_DEV * (distance / STD_DEV_SCALING_DISTANCE),
                        ANGLE_STD_DEV * (distance / STD_DEV_SCALING_DISTANCE)))
            .collect(Collectors.toList()));

    updateSmartDashboard();
    ticksSinceUpdate++;
    if (!poseHolder.isEmpty()) {
      ticksSinceUpdate = 0;
    }
  }

  @Override
  public boolean runsWhenDisabled() {
    return true;
  }

  private void updateSmartDashboard() {
    List<Pose2d> refPoses = poseHolder.stream().flatMap(ref -> ref.refPoses().stream()).toList();
    for (int i = 0; i < refPoses.size(); i++) {
      FieldObject2d fieldObj = swerve.getField().getObject("Reference #" + i);
      if (fieldObjects.size() == i) {
        fieldObjects.add(fieldObj);
      }
      fieldObj.setPose(refPoses.get(i));
    }
    fieldObjects
        .subList(refPoses.size(), fieldObjects.size())
        .removeIf(
            fieldObj -> {
              // Move the object to off-screen, since closing it prevents it from re-appearing later
              fieldObj.setPose(44, 88, new Rotation2d());
              return true;
            });
    LeveledSmartDashboard.INFO.putNumber("TicksSinceVisionUpdate", ticksSinceUpdate);
  }
}
