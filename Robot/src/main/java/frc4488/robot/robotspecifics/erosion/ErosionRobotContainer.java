package frc4488.robot.robotspecifics.erosion;

import au.grapplerobotics.CanBridge;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.net.PortForwarder;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc4488.lib.dashboard.DashboardServer;
import frc4488.lib.dashboard.actions.MusicAction;
import frc4488.lib.dashboard.gui.ButtonWidget;
import frc4488.lib.dashboard.gui.CheckSelectionsWidget;
import frc4488.lib.dashboard.gui.ConnectionIndicatorWidget;
import frc4488.lib.dashboard.gui.DisplayWidget;
import frc4488.lib.dashboard.gui.FieldWidget;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.dashboard.gui.GroupWidget.GroupWidgetDirection;
import frc4488.lib.dashboard.gui.SpacerWidget;
import frc4488.lib.dashboard.gui.TabsWidget;
import frc4488.lib.dashboard.gui.Widget;
import frc4488.lib.drive.SwerveModuleParameters.ModulePosition;
import frc4488.lib.logging.LogManager;
import frc4488.lib.math.RobotParameters;
import frc4488.lib.misc.MatchUtil;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.sensors.vision.Limelight;
import frc4488.lib.sensors.vision.PhotonCamera;
import frc4488.lib.sensors.vision.VisionCamera.CameraPositionConstants;
import frc4488.robot.autonomous.modes.erosion.AutonomousChooser;
import frc4488.robot.commands.drive.DynamicRadiusMeasurement;
import frc4488.robot.commands.drive.RotateTowardsPosition;
import frc4488.robot.commands.drive.SwerveModifierCommand;
import frc4488.robot.commands.drive.SwerveModifierCommand.SwerveModifier;
import frc4488.robot.commands.drive.VisionPoseUpdater;
import frc4488.robot.commands.erosion.HopperAgitation;
import frc4488.robot.commands.erosion.ShootOnTheMove;
import frc4488.robot.constants.Constants;
import frc4488.robot.constants.Constants2026;
import frc4488.robot.robotspecifics.SwerveDriveRobotContainer;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.erosion.Indexer;
import frc4488.robot.subsystems.erosion.Indexer.IndexerMotorState;
import frc4488.robot.subsystems.erosion.Intake;
import frc4488.robot.subsystems.erosion.Intake.RollerSpeed;
import frc4488.robot.subsystems.erosion.Shooter;
import java.nio.charset.StandardCharsets;

public class ErosionRobotContainer extends SwerveDriveRobotContainer {

  private final Intake intake;
  private final Shooter shooter;
  private final Indexer indexer;
  private final PhotonCamera[] photonCameras;
  private final Limelight limelights[];
  private final AutonomousChooser autonomousChooser;

  public ErosionRobotContainer(PreferencesParser prefs, LogManager logger) {
    super(true, prefs, logger);

    intake = new Intake(prefs);
    shooter =
        new Shooter(
            prefs.getInt("ShooterMFlywheelID"),
            prefs.getInt("ShooterFFlywheelID"),
            prefs.getInt("ShooterHoodID"),
            logger,
            prefs);
    indexer = new Indexer(logger, prefs);
    photonCameras = getPhotonCameras(prefs, swerve);
    limelights = getLimelights(prefs, swerve, logger);

    autonomousChooser =
        new AutonomousChooser(
            swerve, intake, shooter, indexer, photonCameras, autoPidControllers, params);

    addSubsystems();

    configureButtonBindings();

    swerve.setSStopped(prefs.getBoolean("SwerveDriveSStopped"));
    for (ModulePosition module : ModulePosition.values()) {
      swerve.setSStopped(module, prefs.getBoolean(module.getCompressedName() + "SStopped"));
    }

    // Photon Vision
    PortForwarder.add(5800, "photonvision.local", 5800);
    PortForwarder.add(1182, "photonvision.local", 1182);
    PortForwarder.add(1184, "photonvision.local", 1184);
    PortForwarder.add(1186, "photonvision.local", 1186);

    // Limelight
    PortForwarder.add(1180, "limelight.local", 5800); // Stream
    PortForwarder.add(5801, "limelight.local", 5801); // Dashboard
    PortForwarder.add(5805, "limelight.local", 5805); // Websocket
  }

  static PhotonCamera[] getPhotonCameras(PreferencesParser prefs, SwerveDrive swerve) {
    JsonArray photonCamerasPrefs =
        prefs.tryGetValue(prefs::getJsonArray, "PhotonVisionConstants", new JsonArray());
    final PhotonCamera[] photonCameras =
        photonCamerasPrefs.asList().stream()
            .map(JsonElement::getAsJsonObject)
            .map(
                photonCamerasPref ->
                    new PhotonCamera(
                        photonCamerasPref.get("Name").getAsString(),
                        photonCamerasPref.get("IpEnding").getAsInt(),
                        photonCamerasPref.get("Port").getAsInt(),
                        CameraPositionConstants.getFromJson(photonCamerasPref),
                        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded)))
            .toArray(PhotonCamera[]::new);

    if (photonCameras.length > 0) {
      MatchUtil.runOnRealMatchDetermination(
          () -> {
            CommandScheduler.getInstance()
                .schedule(
                    VisionPoseUpdater.createForPhotonCameras(
                        swerve,
                        photonCameras,
                        Constants2026.FieldConstants.getInstance().aprilTags));
          });
    }
    return photonCameras;
  }

  static Limelight[] getLimelights(PreferencesParser prefs, SwerveDrive swerve, LogManager logger) {
    JsonArray limelightPrefs = prefs.getJsonArray("LimelightConstants");
    final Limelight limelights[] =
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

    if (limelights.length > 0) {
      MatchUtil.runOnRealMatchDetermination(
          () -> {
            CommandScheduler.getInstance()
                .schedule(
                    VisionPoseUpdater.createForLimelights(
                        swerve, limelights, Constants2026.FieldConstants.getInstance().aprilTags));
          });
    }
    return limelights;
  }

  protected void addSubsystems() {
    super.addSubsystems();
    for (PhotonCamera camera : photonCameras) {
      subsystems.add(camera);
    }
    for (Limelight camera : limelights) {
      subsystems.add(camera);
    }
    subsystems.add(intake);
    subsystems.add(shooter);
    subsystems.add(indexer);
  }

  protected void configureButtonBindings() {
    super.configureButtonBindings();
    bindDebugCommands();

    driverJoystick.rightTrigger().whileTrue(ShootOnTheMove.create(swerve, shooter, indexer));

    // double bindings to decouple the hopper requirement from the shoot command
    driverJoystick.rightTrigger().whileTrue(new HopperAgitation(intake));
    driverJoystick.y().whileTrue(new HopperAgitation(intake));
    driverJoystick.x().whileTrue(new HopperAgitation(intake));

    driverJoystick.y().whileTrue(new ShootOnTheMove(swerve, shooter, indexer, 3290, 21.918));

    driverJoystick
        .leftBumper()
        .whileTrue(
            new StartEndCommand(
                () -> intake.setRollerSpeed(RollerSpeed.Reverse),
                () -> {},
                intake.rollerRequirement));
    driverJoystick
        .leftTrigger()
        .whileTrue(
            new StartEndCommand(
                    () -> intake.setRollerSpeed(RollerSpeed.HighSpeed),
                    () -> {},
                    intake.rollerRequirement)
                .alongWith(
                    new SwerveModifierCommand(swerve)
                        .bindModifier(new Trigger(() -> true), SwerveModifier.forSpeed(0.7))));
    driverJoystick
        .leftTrigger()
        .whileTrue(
            new StartEndCommand(
                () -> intake.hopperPercentOverride(0.15), () -> {}, intake.hopperRequirement));
    driverJoystick
        .x()
        .whileTrue(
            new ShootOnTheMove(swerve, shooter, indexer, 2475, Shooter.HOOD_MINIMUM.getDegrees()));
    driverJoystick
        .b()
        .whileTrue(
            new StartEndCommand(
                () -> swerve.toggleXPattern(true), () -> {}, swerve.defaultPositionRequirement));
    driverJoystick
        .rightBumper()
        .and(driverJoystick.rightTrigger().negate())
        .whileTrue(shooter.preSpin(swerve));
    buttonBox.button(3).onTrue(new InstantCommand(() -> shooter.changeAdjustment(25.00)));
    buttonBox.button(14).onTrue(new InstantCommand(() -> shooter.changeAdjustment(-25.00)));
    buttonBox.button(5).onTrue(new InstantCommand(() -> shooter.resetAdjustment()));
    buttonBox.button(9).onTrue(new InstantCommand(() -> Util.setHubAlwaysActive(true)));
    buttonBox.button(7).onTrue(new InstantCommand(() -> Util.setHubAlwaysActive(false)));
    buttonBox.button(8).whileTrue(shooter.preSpin(swerve));
    buttonBox.button(10).onTrue(new InstantCommand(() -> resetGyro()));
    buttonBox
        .button(11)
        .whileTrue(
            new StartEndCommand(
                    () -> intake.setRollerSpeed(RollerSpeed.PurgeSpeed),
                    () -> {},
                    intake.rollerRequirement)
                .alongWith(
                    new StartEndCommand(
                        () -> intake.hopperPercentOverride(0.15),
                        () -> {},
                        intake.hopperRequirement))
                .alongWith(indexer.indexerCommand(IndexerMotorState.ReverseFull))
                .withName("HopperPurge"));
    buttonBox.button(6).whileTrue(passCommand());

    addCoastButton(Constants.OIConstants.COAST_BUTTON_ID);
  }

  protected void bindDebugCommands() {
    driverJoystick
        .povLeft()
        .whileTrue(
            new StartEndCommand(
                () -> intake.hopperPercentOverride(0.12), () -> {}, intake.hopperRequirement));
    driverJoystick
        .povRight()
        .whileTrue(
            new StartEndCommand(
                () -> intake.hopperPercentOverride(-0.12), () -> {}, intake.hopperRequirement));
    buttonBox
        .button(1)
        .whileTrue(
            new StartEndCommand(
                () -> intake.hopperPercentOverride(-0.12), () -> {}, intake.hopperRequirement));
    buttonBox
        .button(2)
        .whileTrue(
            new StartEndCommand(
                () -> intake.hopperPercentOverride(0.12), () -> {}, intake.hopperRequirement));
    // driverJoystick.povDown().whileTrue(intake.zeroHopperCommand(true));
    // driverJoystick.povUp().whileTrue(intake.zeroHopperCommand(false));
  }

  private static Rotation2d autoAlignToBump(SwerveDrive swerve) {
    SwerveDriveKinematics kinematics = swerve.getKinematics();
    Translation2d[] modules = kinematics.getModules();
    double length = Math.abs(modules[0].getX() * 2);
    double width = Math.abs(modules[0].getY() * 2);
    double[] possibleAngles = new double[4];
    possibleAngles[0] = Math.toDegrees(Math.atan(length / width));
    possibleAngles[1] = 360 - possibleAngles[0];
    possibleAngles[2] = 180 - possibleAngles[0];
    possibleAngles[3] = 180 + possibleAngles[0];
    double currentAngle = swerve.getOdometry().getRotation().getDegrees();
    double closestAngle = 360;
    for (double angle : possibleAngles) {
      if (Math.abs(currentAngle - angle) < Math.abs(currentAngle - closestAngle)) {
        closestAngle = angle;
      }
    }
    return Rotation2d.fromDegrees(closestAngle);
  }

  @Override
  public void onDashboardInit(DashboardServer dashboard) {
    super.onDashboardInit(dashboard);

    dashboard.registerControlsAction("practice");
    dashboard.registerActionHandler("music", new MusicAction(conductor));

    GroupWidget root = dashboard.getWebsite().getWidgets();
    TabsWidget tabs = new TabsWidget();
    root.addWidget(tabs);

    tabs.addTab("Main", createMainDashboardTab(dashboard));
    tabs.addTab("Recovery", createRecoveryDashboardTab(dashboard));
    tabs.addTab("Dev", createDevDashboardTab(dashboard));
  }

  private Widget createMainDashboardTab(DashboardServer dashboard) {
    GroupWidget main = new GroupWidget(GroupWidget.GroupWidgetDirection.HORIZONTAL, true, true);

    GroupWidget leftGroup = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, true, true);
    GroupWidget rightGroup =
        new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, true);
    main.addWidget(leftGroup);
    main.addWidget(rightGroup);

    GroupWidget info = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    info.setSizeLocked(true);
    leftGroup.addWidget(info);

    GroupWidget hood = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    leftGroup.addWidget(hood);
    hood.addWidget(ConnectionIndicatorWidget.forBoolean("Hood Zero", () -> shooter.hoodAtZero()));

    FieldWidget field = new FieldWidget("Field", FieldWidget.FieldYear.Y2026);
    rightGroup.addWidget(field);

    GroupWidget options = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    rightGroup.addWidget(options);

    options.addWidget(new ButtonWidget("Reset Gyro", () -> resetGyro()));

    options.addWidget(
        new ButtonWidget(
            "rezero hopper inwards",
            () -> {
              CommandScheduler.getInstance().schedule(intake.zeroHopperCommand(true));
            }));
    options.addWidget(
        new ButtonWidget(
            "rezero hopper outwards",
            () -> {
              CommandScheduler.getInstance().schedule(intake.zeroHopperCommand(false));
            }));

    options.addWidget(autonomousChooser.widget);

    options.addWidget(
        new CheckSelectionsWidget("Check Selections", dashboard, autonomousChooser.widget));

    return main;
  }

  private Widget createRecoveryDashboardTab(DashboardServer dashboard) {
    GroupWidget recovery = new GroupWidget(GroupWidgetDirection.VERTICAL, false, false);

    GroupWidget sStop = new GroupWidget(GroupWidget.GroupWidgetDirection.HORIZONTAL, true, false);
    recovery.addWidget(sStop);

    GroupWidget subsystems =
        new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    sStop.addWidget(subsystems);
    subsystems.addWidget(new DisplayWidget("Subsystems"));

    GroupWidget drive = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    sStop.addWidget(drive);
    drive.addWidget(new DisplayWidget("Drive"));

    recovery.addWidget(new ButtonWidget("Zero Swerve", swerve::zeroSensors));

    recovery.addWidget(
        new DisplayWidget(
            new String(
                dashboard.getWebsite().getFile("controls/practice.txt"), StandardCharsets.UTF_8),
            DisplayWidget.Size.SMALL));

    recovery.addWidget(new SpacerWidget());

    return recovery;
  }

  private Widget createDevDashboardTab(DashboardServer dashboard) {
    GroupWidget dev = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, true);

    GroupWidget sysId = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    dev.addWidget(sysId);

    sysId.addWidget(new DisplayWidget("Sys ID"));

    GroupWidget sysIdColumns = new GroupWidget(GroupWidgetDirection.HORIZONTAL, true, false);
    sysId.addWidget(sysIdColumns);

    GroupWidget swerveSysId = new GroupWidget(GroupWidgetDirection.VERTICAL, false, false);
    sysIdColumns.addWidget(swerveSysId);
    swerve.addSysIdWidgets(swerveSysId, autoPidControllers.thetaPidController);

    GroupWidget shooterSysId = new GroupWidget(GroupWidgetDirection.VERTICAL, false, false);
    sysIdColumns.addWidget(shooterSysId);
    shooter.addFlywheelSysIdWidgets(shooterSysId);

    GroupWidget hoodSysId = new GroupWidget(GroupWidgetDirection.VERTICAL, false, false);
    sysIdColumns.addWidget(hoodSysId);
    shooter.addHoodSysIdWidgets(hoodSysId);

    GroupWidget misc = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    dev.addWidget(misc);

    misc.addWidget(new DisplayWidget("Misc"));

    misc.addWidget(new ButtonWidget("Start Grapple Server", () -> CanBridge.runTCP()));

    misc.addWidget(
        new ButtonWidget(
            "Measure Wheel Radius",
            () ->
                CommandScheduler.getInstance()
                    .schedule(
                        DynamicRadiusMeasurement.wheelRadiusCharacterization(
                            swerve, RobotParameters.fromPrefs(prefs)))));

    return dev;
  }

  public Command alignToHub() {
    return new RotateTowardsPosition(
        swerve,
        autoPidControllers.thetaPidController,
        () -> Constants2026.FieldConstants.Hub.CENTER.getPos(),
        Rotation2d.fromRadians(0));
  }

  // TODO this needs to be debugged
  public Command passCommand() {
    return shooter
        .staticShoot(
            () -> 1300 + 200 * swerve.getOdometry().getX(), () -> Rotation2d.fromDegrees(40.0))
        .alongWith(
            new RunCommand(
                    () -> {
                      if (shooter.isReady()) {
                        indexer.setIndexerMotorState(IndexerMotorState.ForwardFull);
                        indexer.setFeederRPM(3000);
                      } else {
                        indexer.setIndexerMotorState(IndexerMotorState.Off);
                        indexer.setFeederRPM(0);
                      }
                    },
                    indexer)
                .alongWith(new HopperAgitation(intake)));
  }

  public void resetGyro() {
    swerve.resetOdometry(new Pose2d(swerve.getOdometry().getTranslation(), Rotation2d.kZero), true);
  }

  @Override
  public Command getAutonomousCommand() {
    return autonomousChooser
        .getCommand()
        .until(() -> !DriverStation.isAutonomousEnabled())
        .andThen(
            new InstantCommand(
                () -> autonomousChooser.cacheCommand(autonomousChooser.widget.getSelected())))
        .ignoringDisable(true);
  }
}
