package frc4488.robot.robotspecifics.swerve;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.Pair;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.net.PortForwarder;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.button.RobotModeTriggers;
import frc4488.lib.commands.DoneCycleCommand;
import frc4488.lib.controlsystems.DoneCycleMachine;
import frc4488.lib.dashboard.DashboardServer;
import frc4488.lib.dashboard.gui.ButtonWidget;
import frc4488.lib.dashboard.gui.FieldWidget;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.logging.LogManager;
import frc4488.lib.misc.MatchUtil;
import frc4488.lib.operator.POVRange;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.sensors.vision.Limelight;
import frc4488.lib.sensors.vision.PhotonCamera;
import frc4488.lib.sensors.vision.VisionCamera.CameraPositionConstants;
import frc4488.robot.Robot;
import frc4488.robot.commands.drive.DynamicRadiusMeasurement;
import frc4488.robot.commands.drive.LockedSwerveDrive;
import frc4488.robot.commands.drive.LockedSwerveDrive.LockedMode;
import frc4488.robot.commands.drive.SwerveModifierCommand;
import frc4488.robot.commands.drive.SwerveModifierCommand.SwerveModifier;
import frc4488.robot.commands.drive.VisionPoseUpdater;
import frc4488.robot.commands.eruption.drive.VisionAlignToTarget;
import frc4488.robot.commands.other.InitPositionFromTag;
import frc4488.robot.constants.Constants.DriveTrainConstants;
import frc4488.robot.constants.Constants2026;
import frc4488.robot.robotspecifics.SwerveDriveRobotContainer;
import frc4488.robot.subsystems.drive.QuestNavSubsystem;
import java.util.NoSuchElementException;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class SwervyRobotContainer extends SwerveDriveRobotContainer {

  private final PhotonCamera[] photonCameras;
  private final Limelight[] limelights;
  private final QuestNavSubsystem questNav;

  /**
   * The robot container for our basic swerve drive robot, this is where all classes relevant to
   * this robot are created and where its default command(s) are set
   */
  public SwervyRobotContainer(PreferencesParser prefs, LogManager logger) {
    super(true, prefs, logger);

    JsonArray photonCamerasPrefs = prefs.getJsonArray("PhotonVisionConstants");
    photonCameras =
        photonCamerasPrefs.asList().stream()
            .map(JsonElement::getAsJsonObject)
            .map(
                photonCamerasPref ->
                    new PhotonCamera(
                        photonCamerasPref.get("Name").getAsString(),
                        photonCamerasPref.get("IpEnding").getAsInt(),
                        photonCamerasPref.get("Port").getAsInt(),
                        CameraPositionConstants.getFromJson(photonCamerasPref),
                        AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeWelded)))
            .toArray(PhotonCamera[]::new);

    JsonArray limelightPrefs = prefs.getJsonArray("LimelightConstants");
    limelights =
        limelightPrefs.asList().stream()
            .map(JsonElement::getAsJsonObject)
            .map(
                limelightPref ->
                    new Limelight(
                        limelightPref.get("Name").getAsString(),
                        limelightPref.get("IpEnding").getAsInt(),
                        CameraPositionConstants.getFromJson(limelightPref),
                        true,
                        logger))
            .toArray(Limelight[]::new);
    questNav = new QuestNavSubsystem(prefs);

    // auto = new AutonomousChooser(swerve, autoPidControllers, params, logger);
    addSubsystems();
    configureButtonBindings();

    MatchUtil.runOnRealMatchDetermination(
        () -> {
          CommandScheduler.getInstance()
              .schedule(
                  VisionPoseUpdater.createForLimelights(
                      swerve, limelights, Constants2026.FieldConstants.getInstance().aprilTags));
        });

    PortForwarder.add(1180, "limelight.local", 5800); // Stream
    PortForwarder.add(5801, "limelight.local", 5801); // Dashboard
    PortForwarder.add(5805, "limelight.local", 5805); // Websocket

    RobotModeTriggers.disabled()
        .whileTrue(
            InitPositionFromTag.createQuest(swerve, limelights[0], questNav)
                .withName("limelightPoseInit")
                .ignoringDisable(true));

    questNav.setDefaultCommand(questNav.pushQuestDataCommand(swerve));
  }

  protected void addSubsystems() {
    super.addSubsystems();
    for (PhotonCamera camera : photonCameras) {
      subsystems.add(camera);
    }
    for (Limelight camera : limelights) {
      subsystems.add(camera);
    }
    subsystems.add(questNav);
  }

  private PhotonCamera getCamera(String name) {
    for (PhotonCamera camera : photonCameras) {
      if (camera.getName().equals(name)) {
        return camera;
      }
    }
    throw new NoSuchElementException("Camera " + name + " does not exist");
  }

  protected void configureButtonBindings() {
    super.configureButtonBindings();

    driverJoystick
        .leftTrigger(0.75)
        .toggleOnTrue(
            new SwerveModifierCommand(swerve)
                .bindModifierToggle(buttonBox.button(1), SwerveModifier.forSpeed(0.25))
                .bindModifierToggle(buttonBox.button(2), SwerveModifier.forSpeed(0.1, 0.15))
                .bindModifier(
                    new POVRange(driverJoystick, POVRange.UP),
                    SwerveModifier.forCenterOffset(0.5, 0))
                .bindModifier(
                    new POVRange(driverJoystick, POVRange.DOWN),
                    SwerveModifier.forCenterOffset(-0.5, 0))
                .bindModifier(
                    new POVRange(driverJoystick, POVRange.RIGHT),
                    SwerveModifier.forCenterOffset(0, -0.5))
                .bindModifier(
                    new POVRange(driverJoystick, POVRange.LEFT),
                    SwerveModifier.forCenterOffset(0, 0.5)));

    driverJoystick
        .rightTrigger(0.75)
        .toggleOnTrue(new LockedSwerveDrive(swerve, LockedMode.XShape));

    DoneCycleCommand<VisionAlignToTarget> visionAlign =
        new DoneCycleCommand<>(
                new VisionAlignToTarget(
                    swerve,
                    getCamera("PhotonVision-back-left"),
                    DriveTrainConstants.SWERVE_ROTATION_MAX_SPEED,
                    () -> {
                      Pair<Double, Double> driveValues = getDriverLeftStickInput().get();
                      return driveValues.getFirst() == 0 && driveValues.getSecond() == 0;
                    }),
                true)
            .withDoneCycles(
                DoneCycleMachine.supplierWithMinCycles(
                        getCamera("PhotonVision-back-left")::hasTargets, 10)
                    .withName("Has targets"))
            .withDoneCycles(
                cmd ->
                    DoneCycleMachine.supplierWithMinCycles(
                            cmd::pidAtSetpoint, VisionAlignToTarget.MIN_AT_SETPOINT_CYCLES)
                        .withName("At setpoint"));

    driverJoystick.y().toggleOnTrue(visionAlign);
  }

  public Command getAutonomousCommand() {
    return new InstantCommand();
  }

  @Override
  public void onDashboardInit(DashboardServer dashboard) {
    super.onDashboardInit(dashboard);

    GroupWidget root = dashboard.getWebsite().getWidgets();
    root.setDirection(GroupWidget.GroupWidgetDirection.VERTICAL);

    root.addWidget(photonCameras[0].createWidget());
    root.addWidget(new FieldWidget("Field", FieldWidget.FieldYear.Y2025));

    GroupWidget options = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    options.setSizeLocked(true);
    root.addWidget(options);

    options.addWidget(
        new ButtonWidget(
            "Reset Gyro",
            () -> {
              swerve.resetOdometry(
                  new Pose2d(swerve.getOdometry().getTranslation(), Rotation2d.kZero), true);
              questNav.setPose(swerve.getOdometry(), swerve.getGyroYaw());
            }));

    options.addWidget(
        new ButtonWidget(
            "Measure Wheel Radius",
            () ->
                CommandScheduler.getInstance()
                    .schedule(
                        DynamicRadiusMeasurement.wheelRadiusCharacterization(swerve, params))));

    swerve.addSysIdWidgets(options, autoPidControllers.thetaPidController);
  }
}
