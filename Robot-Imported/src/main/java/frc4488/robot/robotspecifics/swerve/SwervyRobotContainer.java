package frc4488.robot.robotspecifics.swerve;

import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.net.PortForwarder;
import org.wpilib.command2.Command;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.InstantCommand;
import frc4488.lib.dashboard.DashboardServer;
import frc4488.lib.dashboard.gui.ButtonWidget;
import frc4488.lib.dashboard.gui.FieldWidget;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.logging.LogManager;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.sensors.vision.AprilTagCamera.CameraPositionConstants;
import frc4488.lib.sensors.vision.Limelight;
import frc4488.robot.Robot;
import frc4488.robot.commands.drive.AutoAlign;
import frc4488.robot.commands.drive.DynamicRadiusMeasurement;
import frc4488.robot.robotspecifics.SwerveDriveRobotContainer;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and button mappings) should be declared here.
 */
public class SwervyRobotContainer extends SwerveDriveRobotContainer {

  // private final PhotonCamera[] photonCameras;
  private final Limelight[] limelights;

  /**
   * The robot container for our basic swerve drive robot, this is where all classes relevant to
   * this robot are created and where its default command(s) are set
   */
  public SwervyRobotContainer(PreferencesParser prefs, LogManager logger) {
    super(true, prefs, logger);

    JsonArray limelightPrefs = prefs.getJsonArray("LimelightConstants");
    limelights =
        limelightPrefs.asList().stream()
            .map(JsonElement::getAsJsonObject)
            .map(
                limelightPref ->
                    new Limelight(
                            limelightPref.get("Name").getAsString(),
                            limelightPref.get("IpEnding").getAsInt(),
                            CameraPositionConstants.getFromJson(limelightPref))
                        .withPushDataCommand(swerve))
            .toArray(Limelight[]::new);

    // auto = new AutonomousChooser(swerve, autoPidControllers, params, logger);
    addSubsystems();
    configureButtonBindings();

    PortForwarder.add(1180, "limelight.local", 5800); // Stream
    PortForwarder.add(5801, "limelight.local", 5801); // Dashboard
    PortForwarder.add(5805, "limelight.local", 5805); // Websocket
  }

  protected void addSubsystems() {
    super.addSubsystems();
    /*for (PhotonCamera camera : photonCameras) {
      subsystems.add(camera);
    }*/
    for (Limelight camera : limelights) {
      subsystems.add(camera);
    }
  }

  /*private PhotonCamera getCamera(String name) {
    for (PhotonCamera camera : photonCameras) {
      if (camera.getName().equals(name)) {
        return camera;
      }
    }
    throw new NoSuchElementException("Camera " + name + " does not exist");
  }*/

  protected void configureButtonBindings() {
    super.configureButtonBindings();
    driverJoystick
        .leftBumper()
        .whileTrue(
            AutoAlign.autoAlignFinishing(
                new Pose2d(10.879, 7.432, Rotation2d.fromDegrees(-10)),
                swerve,
                autoPidControllers,
                0.04,
                0.2,
                5,
                15));
    driverJoystick
        .rightBumper()
        .whileTrue(
            AutoAlign.autoAlignFinishing(
                new Pose2d(13.097, 7.415, Rotation2d.fromDegrees(170)),
                swerve,
                autoPidControllers,
                0.04,
                0.2,
                5,
                15));
  }

  public Command getAutonomousCommand() {
    return new InstantCommand();
  }

  @Override
  public void onDashboardInit(DashboardServer dashboard) {
    super.onDashboardInit(dashboard);

    GroupWidget root = dashboard.getWebsite().getWidgets();
    root.setDirection(GroupWidget.GroupWidgetDirection.VERTICAL);

    // root.addWidget(photonCameras[0].createWidget());
    root.addWidget(new FieldWidget("Field", FieldWidget.FieldYear.Y2026));

    GroupWidget options = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    options.setSizeLocked(true);
    root.addWidget(options);

    options.addWidget(
        new ButtonWidget(
            "Reset Gyro",
            () -> {
              swerve.resetPose(
                  new Pose2d(swerve.getPose().getTranslation(), Rotation2d.ZERO), true);
            }));

    options.addWidget(
        new ButtonWidget(
            "Measure Wheel Radius",
            () ->
                CommandScheduler.getInstance()
                    .schedule(
                        DynamicRadiusMeasurement.wheelRadiusCharacterization(swerve, prefs))));

    // swerve.addSysIdWidgets(options, autoPidControllers.thetaPidController);
  }
}
