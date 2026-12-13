package frc4488.lib.sensors.vision;

import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;

import com.limelightvision.IMUMode;
import com.limelightvision.PoseEstimateType;

import org.wpilib.driverstation.RobotState;
import frc4488.lib.dashboard.gui.CameraWidget;
import frc4488.robot.subsystems.drive.SwerveDrive;
import java.util.Arrays;
import java.util.Optional;

public class Limelight extends AprilTagCamera {

  private final com.limelightvision.Limelight limelight;

  public Limelight(String name, int ipEnding, CameraPositionConstants cameraConstants) {
    super(name, ipEnding, cameraConstants);
    limelight = new com.limelightvision.Limelight(name);
  }

  public Optional<PoseEstimate> getRobotPose(SwerveDrive swerve) {
    limelight.setRobotOrientation(swerve.getHeading().getDegrees(), true);

    com.limelightvision.PoseEstimate estimate =
        limelight.getPoseEstimate(PoseEstimateType.MT2_WPIBLUE);

    Arrays.stream(limelight.getLatestResults().fiducialTargets)
        .map(tag -> (int) tag.fiducialId)
        .forEach(swerve.visibleTagIDs::add);

    if (estimate == null || estimate.fieldedTagCount == 0) {
      return Optional.empty();
    }

    double bestTagDist = limelight.getTargetDistanceMeters();
    double std = BASE_STANDARD_ESIMATION_DEVIATION * bestTagDist / estimate.fieldedTagCount;
    Matrix<N3, N1> standardDeviations = VecBuilder.fill(std, std, 1000000);

    return Optional.of(
        new PoseEstimate(estimate.pose, estimate.timestampSeconds, standardDeviations));
  }

  public CameraWidget createWidget() {
    return CameraWidget.forLimelight(ipEnding);
  }

  @Override
  public void periodic() {
    if (RobotState.isEnabled()) {
      limelight.setIMUMode(IMUMode.INTERNAL_EXTERNAL_ASSIST);
    } else {
      limelight.setIMUMode(IMUMode.EXTERNAL_SEED_INTERNAL);
    }
  }

  @Override
  public void zeroSensors() {}
}
