package frc4488.lib.sensors.vision;

import com.google.gson.Gson;
import com.google.gson.JsonObject;
import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.geometry.Transform3d;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.command2.RunCommand;
import frc4488.lib.dashboard.gui.CameraWidget;
import frc4488.lib.math.JSONPosition;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.subsystems.drive.SwerveDrive;
import java.util.Optional;

public abstract class AprilTagCamera extends ShockwaveSubsystemBase {

  protected final String name;
  protected final int ipEnding;
  protected final CameraPositionConstants cameraConstants;

  protected static final double BASE_STANDARD_ESIMATION_DEVIATION = 0.1;

  public AprilTagCamera(String name, int ipEnding, CameraPositionConstants cameraConstants) {
    this.name = name;
    this.ipEnding = ipEnding;
    this.cameraConstants = cameraConstants;
  }

  public abstract Optional<PoseEstimate> getRobotPose(SwerveDrive swerve);

  public AprilTagCamera withPushDataCommand(SwerveDrive swerve) {
    setDefaultCommand(
        new RunCommand(
                () ->
                    getRobotPose(swerve)
                        .ifPresent(
                            estimate ->
                                swerve.consumeVisionEstimate(
                                    estimate.pose, estimate.timestamp, estimate.std)),
                this)
            .ignoringDisable(true)
            .withName(name + " push data command"));
    return this;
  }

  public abstract CameraWidget createWidget();

  public record PoseEstimate(
      Pose2d pose, double timestamp, @SuppressFBWarnings({"EI_EXPOSE_REP"}) Matrix<N3, N1> std) {}

  public static class CameraPositionConstants {
    public static CameraPositionConstants getFromJson(JsonObject limelightConstantsJSON) {
      return new CameraPositionConstants(
          new Gson()
              .fromJson(limelightConstantsJSON.get("Position"), JSONPosition.class)
              .toTransform());
    }

    /** Height of the camera off the ground in meters */
    public final double camHeight;

    /** Pitch of the camera, where 0 is level with the ground, and pointed upwards is negative */
    public final Rotation2d camToNormalAngle;

    /**
     * Transform representing position (in meters) and orientation of the camera (relative to the
     * robot)
     */
    public final Transform3d robotCenterToCamera;

    /**
     * @param robotCenterToCamera Transform representing position (in meters) and orientation of the
     *     camera (relative to the robot)
     */
    public CameraPositionConstants(Transform3d robotCenterToCamera) {
      camHeight = robotCenterToCamera.getZ();
      camToNormalAngle = new Rotation2d(robotCenterToCamera.getRotation().getY());
      this.robotCenterToCamera = robotCenterToCamera;
    }
  }
}
