package frc4488.robot.robotspecifics.riptide;

import au.grapplerobotics.CanBridge;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.net.PortForwarder;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc4488.lib.dashboard.DashboardServer;
import frc4488.lib.dashboard.actions.MusicAction;
import frc4488.lib.dashboard.gui.ButtonWidget;
import frc4488.lib.dashboard.gui.ConnectionIndicatorWidget;
import frc4488.lib.dashboard.gui.DisplayWidget;
import frc4488.lib.dashboard.gui.FieldWidget;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.dashboard.gui.GroupWidget.GroupWidgetDirection;
import frc4488.lib.dashboard.gui.SpacerWidget;
import frc4488.lib.dashboard.gui.SwitchWidget;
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
import frc4488.lib.wpiextensions.PriorityManager;
import frc4488.robot.autonomous.modes.riptide.AutonomousChooser;
import frc4488.robot.commands.LEDs.SetLEDMode;
import frc4488.robot.commands.drive.DynamicRadiusMeasurement;
import frc4488.robot.commands.drive.VisionPoseUpdater;
import frc4488.robot.commands.riptide.AlgaeIntake;
import frc4488.robot.commands.riptide.CoralIntake;
import frc4488.robot.commands.riptide.CoralScore;
import frc4488.robot.commands.riptide.ZeroExtension;
import frc4488.robot.constants.Constants;
import frc4488.robot.constants.Constants2025;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefAlign;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefHeight;
import frc4488.robot.robotspecifics.SwerveDriveRobotContainer;
import frc4488.robot.subsystems.leds.LEDConductorEventListener;
import frc4488.robot.subsystems.leds.RaspberryPiLEDController;
import frc4488.robot.subsystems.riptide.Arm;
import frc4488.robot.subsystems.riptide.Arm.Position;
import frc4488.robot.subsystems.riptide.Manipulator;
import frc4488.robot.subsystems.riptide.RiptideLEDModes;
import java.nio.charset.StandardCharsets;
import java.util.Set;

public class RiptideRobotContainer extends SwerveDriveRobotContainer {

  private final Arm arm;
  private final Manipulator manipulator;
  private final PhotonCamera[] photonCameras;
  private final Limelight[] limelights;
  private final RaspberryPiLEDController leds;
  private final PriorityManager<RiptideLEDModes.Priorities> ledPriorities;
  private final AutonomousChooser auto;

  public RiptideRobotContainer(PreferencesParser prefs, LogManager logger) {
    super(true, prefs, logger);
    arm = new Arm(prefs);
    manipulator = new Manipulator(prefs);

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

    leds = new RaspberryPiLEDController("Riptide", RiptideLEDModes.disabled());
    leds.setDefaultCommand(
        Commands.either(
            new SetLEDMode(leds, RiptideLEDModes.enabled()),
            new SetLEDMode(leds, RiptideLEDModes.disabled()),
            RobotState::isEnabled));
    ledPriorities =
        new PriorityManager.SubsystemPriorityManager<>(leds, RiptideLEDModes.Priorities.class);
    conductor.addEventListener(
        new LEDConductorEventListener<>(
            conductor,
            ledPriorities,
            RiptideLEDModes.Priorities.MUSIC,
            RiptideLEDModes.Priorities::setMode));
    ledPriorities.enableTempState(RiptideLEDModes.Priorities.STARTUP);
    configureLEDAnimations();

    auto =
        new AutonomousChooser(
            swerve, arm, manipulator, autoPidControllers, fineAutoPidControllers, params, logger);

    addSubsystems();
    configureButtonBindings();

    arm.setSStopped(prefs.getBoolean("ArmSStopped"));
    arm.setShoulderSStopped(prefs.getBoolean("ShoulderSStopped"));
    arm.setExtensionSStopped(prefs.getBoolean("ExtensionSStopped"));
    manipulator.setSStopped(prefs.getBoolean("ManipulatorSStopped"));
    swerve.setSStopped(prefs.getBoolean("SwerveDriveSStopped"));
    for (ModulePosition module : ModulePosition.values()) {
      swerve.setSStopped(module, prefs.getBoolean(module.getCompressedName() + "SStopped"));
    }

    MatchUtil.runOnRealMatchDetermination(
        () -> {
          CommandScheduler.getInstance()
              .schedule(
                  VisionPoseUpdater.createForPhotonCameras(
                      swerve, photonCameras, Constants2025.FieldConstants.getInstance().aprilTags));
        });

    // Photon Vision
    PortForwarder.add(5800, "photonvision.local", 5800);
    PortForwarder.add(1182, "photonvision.local", 1182);
    PortForwarder.add(1184, "photonvision.local", 1184);
    PortForwarder.add(1186, "photonvision.local", 1186);

    // Limelight
    PortForwarder.add(1180, "limelight.local", 5800); // Stream
    PortForwarder.add(5801, "limelight.local", 5801); // Dashboard
    PortForwarder.add(5805, "limelight.local", 5805); // Websocket

    // LEDs
    PortForwarder.add(5804, "10.44.88.15", 80);
  }

  protected void addSubsystems() {
    super.addSubsystems();
    subsystems.add(arm);
    subsystems.add(manipulator);
    for (PhotonCamera camera : photonCameras) {
      subsystems.add(camera);
    }
    for (Limelight limelight : limelights) {
      subsystems.add(limelight);
    }
    subsystems.add(leds);
  }

  protected void configureButtonBindings() {
    super.configureButtonBindings();

    // Climbing
    driverJoystick.rightTrigger().whileTrue(arm.moveTo(Position.CLIMB_UP));
    driverJoystick.leftTrigger().onTrue(arm.moveTo(Position.CLIMB_DOWN));

    // Coral intaking
    driverJoystick
        .x()
        .whileTrue(
            CoralIntake.guidedIntakeNearest(
                swerve, arm, manipulator, autoPidControllers.thetaPidController));
    buttonBox
        .button(14)
        .whileTrue(
            Commands.deferredProxy(
                    () ->
                        arm.getTargetArmPosition() == Arm.Position.HP_INTAKE
                            ? CoralIntake.intakeWithArmPersistent(arm, manipulator)
                            : manipulator.intakeCoralCommand(arm.getTargetArmPosition().isOnBack()))
                .withName("Coral Intake"));
    buttonBox
        .button(15)
        .whileTrue(
            Commands.deferredProxy(
                    () ->
                        manipulator.intakeCoralBlindCommand(arm.getTargetArmPosition().isOnBack()))
                .withName("Blind Coral Intake"));
    buttonBox
        .button(16)
        .whileTrue(
            Commands.either(
                    manipulator.outtakeAlgaeCommand(),
                    Commands.defer(
                        () ->
                            manipulator.outtakeCoralCommand(
                                arm.getTargetArmPosition().isOnBack(), false),
                        Set.of(manipulator)),
                    manipulator::hasAlgae)
                .withName("Outtake"));

    // Coral scoring: Manual
    buttonBox.button(6).whileTrue(arm.moveTo(Position.CORAL_L1));
    buttonBox.button(3).whileTrue(arm.moveTo(Position.CORAL_L2));
    buttonBox.button(4).whileTrue(arm.moveTo(Position.CORAL_L3));
    buttonBox.button(5).whileTrue(arm.moveTo(Position.CORAL_L4));

    // Coral scoring: Auto
    buttonBox
        .button(7)
        .whileTrue(
            CoralScore.guidedScoreNearest(
                swerve,
                arm,
                manipulator,
                fineAutoPidControllers,
                buttonBox.button(1),
                ReefAlign.LEFT,
                ReefHeight.L2));
    buttonBox
        .button(8)
        .whileTrue(
            CoralScore.guidedScoreNearest(
                swerve,
                arm,
                manipulator,
                fineAutoPidControllers,
                buttonBox.button(1),
                ReefAlign.LEFT,
                ReefHeight.L3));
    buttonBox
        .button(9)
        .whileTrue(
            CoralScore.guidedScoreNearest(
                swerve,
                arm,
                manipulator,
                fineAutoPidControllers,
                buttonBox.button(1),
                ReefAlign.LEFT,
                ReefHeight.L4));
    buttonBox
        .button(10)
        .whileTrue(
            CoralScore.guidedScoreCenterL1Nearest(
                swerve, arm, manipulator, fineAutoPidControllers, buttonBox.button(1)));
    buttonBox
        .button(11)
        .whileTrue(
            CoralScore.guidedScoreNearest(
                swerve,
                arm,
                manipulator,
                fineAutoPidControllers,
                buttonBox.button(1),
                ReefAlign.RIGHT,
                ReefHeight.L2));
    buttonBox
        .button(12)
        .whileTrue(
            CoralScore.guidedScoreNearest(
                swerve,
                arm,
                manipulator,
                fineAutoPidControllers,
                buttonBox.button(1),
                ReefAlign.RIGHT,
                ReefHeight.L3));
    buttonBox
        .button(13)
        .whileTrue(
            CoralScore.guidedScoreNearest(
                swerve,
                arm,
                manipulator,
                fineAutoPidControllers,
                buttonBox.button(1),
                ReefAlign.RIGHT,
                ReefHeight.L4));

    // Algae intaking
    buttonBox
        .button(2)
        .and(buttonBox.button(6).or(buttonBox.button(3)).or(buttonBox.button(4)).negate())
        .whileTrue(
            AlgaeIntake.guidedReefIntakeNearest(swerve, arm, manipulator, autoPidControllers));
    buttonBox.button(2).and(buttonBox.button(6)).whileTrue(arm.moveTo(Arm.Position.PROCESSOR));
    buttonBox.button(2).and(buttonBox.button(3)).whileTrue(arm.moveTo(Arm.Position.ALGAE_L2));
    buttonBox.button(2).and(buttonBox.button(4)).whileTrue(arm.moveTo(Arm.Position.ALGAE_L3));

    // Algae scoring
    // buttonBox
    //     .button(1)
    //     .whileTrue(AlgaeScore.guidedScoreInProcessor(swerve, arm, manipulator,
    // autoPidControllers));

    // Arm Adjustments
    driverJoystick.povUp().whileTrue(arm.adjustExtensionRepeatedly(0.001));
    driverJoystick.povDown().whileTrue(arm.adjustExtensionRepeatedly(-0.001));
    driverJoystick.povRight().whileTrue(arm.adjustShoulderRepeatedly(0.0003));
    driverJoystick.povLeft().whileTrue(arm.adjustShoulderRepeatedly(-0.0003));

    addCoastButton(Constants.OIConstants.COAST_BUTTON_ID);
  }

  private void configureLEDAnimations() {
    new Trigger(RobotState::isEnabled)
        .whileTrue(ledPriorities.toggleState(RiptideLEDModes.Priorities.ENABLED));
    new Trigger(manipulator::isCoralInIntake)
        .whileTrue(
            ledPriorities.toggleTempState(RiptideLEDModes.Priorities.INTOOK).ignoringDisable(true));
    new Trigger(() -> arm.getTargetArmPosition() == Arm.Position.CLIMB_UP)
        .onTrue(
            ledPriorities
                .toggleState(RiptideLEDModes.Priorities.CLIMBING)
                .raceWith(
                    new WaitUntilCommand(RobotState::isDisabled)
                        .andThen(new WaitUntilCommand(RobotState::isEnabled)))
                .ignoringDisable(true));
  }

  @Override
  public void onDashboardInit(DashboardServer dashboard) {
    super.onDashboardInit(dashboard);

    dashboard.registerControlsAction("riptide");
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

    GroupWidget cameras = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, true, true);
    leftGroup.addWidget(cameras);

    GroupWidget frontCameras =
        new GroupWidget(GroupWidget.GroupWidgetDirection.HORIZONTAL, true, true);
    cameras.addWidget(frontCameras);
    frontCameras.addWidget(photonCameras[0].createWidget());
    if (limelights.length > 0) {
      frontCameras.addWidget(limelights[0].createWidget());
    }

    GroupWidget backCameras =
        new GroupWidget(GroupWidget.GroupWidgetDirection.HORIZONTAL, true, true);
    cameras.addWidget(backCameras);
    backCameras.addWidget(photonCameras[1].createWidget());
    backCameras.addWidget(photonCameras[2].createWidget());

    GroupWidget info = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    info.setSizeLocked(true);
    leftGroup.addWidget(info);
    info.addWidget(
        ConnectionIndicatorWidget.forBoolean("Shoulder Converged", arm::isShoulderAtTarget));
    info.addWidget(
        ConnectionIndicatorWidget.forBoolean("Extension Converged", arm::isExtensionAtTarget));

    FieldWidget field = new FieldWidget("Field", FieldWidget.FieldYear.Y2025);
    auto.addFieldButtons(field);
    rightGroup.addWidget(field);

    GroupWidget options = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    rightGroup.addWidget(options);

    auto.addPresetDropdown(options);

    options.addWidget(
        new ButtonWidget(
            "Reset Gyro",
            () ->
                swerve.resetOdometry(
                    new Pose2d(swerve.getOdometry().getTranslation(), Rotation2d.kZero), true)));

    options.addWidget(new ButtonWidget("Zero Shoulder", arm::zeroSensors));
    options.addWidget(
        new ButtonWidget(
            "Zero Extension",
            () -> CommandScheduler.getInstance().schedule(ZeroExtension.create(arm))));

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
    subsystems.addWidget(
        new SwitchWidget("S-Stop Arm", false)
            .followEnabled(arm::isSStopped)
            .addListener(arm::setSStopped));
    subsystems.addWidget(
        new SwitchWidget("S-Stop Shoulder", false)
            .followEnabled(arm::isShoulderSStopped)
            .addListener(arm::setShoulderSStopped));
    subsystems.addWidget(
        new SwitchWidget("S-Stop Extension", false)
            .followEnabled(arm::isExtensionSStopped)
            .addListener(arm::setExtensionSStopped));
    subsystems.addWidget(
        new SwitchWidget("S-Stop Manipulator", false)
            .followEnabled(manipulator::isSStopped)
            .addListener(manipulator::setSStopped));

    GroupWidget drive = new GroupWidget(GroupWidget.GroupWidgetDirection.VERTICAL, false, false);
    sStop.addWidget(drive);
    drive.addWidget(new DisplayWidget("Drive"));
    drive.addWidget(
        new SwitchWidget("S-Stop Drive", false)
            .followEnabled(swerve::isSStopped)
            .addListener(swerve::setSStopped));
    drive.addWidget(
        new SwitchWidget("S-Stop Front Left", false)
            .followEnabled(() -> swerve.isSpecificallySStopped(ModulePosition.FRONT_LEFT))
            .addListener(value -> swerve.setSStopped(ModulePosition.FRONT_LEFT, value)));
    drive.addWidget(
        new SwitchWidget("S-Stop Front Right", false)
            .followEnabled(() -> swerve.isSpecificallySStopped(ModulePosition.FRONT_RIGHT))
            .addListener(value -> swerve.setSStopped(ModulePosition.FRONT_RIGHT, value)));
    drive.addWidget(
        new SwitchWidget("S-Stop Back Left", false)
            .followEnabled(() -> swerve.isSpecificallySStopped(ModulePosition.BACK_LEFT))
            .addListener(value -> swerve.setSStopped(ModulePosition.BACK_LEFT, value)));
    drive.addWidget(
        new SwitchWidget("S-Stop Back Right", false)
            .followEnabled(() -> swerve.isSpecificallySStopped(ModulePosition.BACK_RIGHT))
            .addListener(value -> swerve.setSStopped(ModulePosition.BACK_RIGHT, value)));

    recovery.addWidget(new ButtonWidget("Zero Swerve", swerve::zeroSensors));

    recovery.addWidget(
        new SwitchWidget("Rainbow", false)
            .addListener(
                enabled -> ledPriorities.setState(RiptideLEDModes.Priorities.RAINBOW, enabled)));

    recovery.addWidget(
        new DisplayWidget(
            new String(
                dashboard.getWebsite().getFile("controls/riptide.txt"), StandardCharsets.UTF_8),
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

    GroupWidget shoulderSysId = new GroupWidget(GroupWidgetDirection.VERTICAL, false, false);
    sysIdColumns.addWidget(shoulderSysId);
    arm.addShoulderSysIdWidgets(shoulderSysId);

    GroupWidget extensionSysId = new GroupWidget(GroupWidgetDirection.VERTICAL, false, false);
    sysIdColumns.addWidget(extensionSysId);
    arm.addExtensionSysIdWidgets(extensionSysId);

    GroupWidget manipulatorSysId = new GroupWidget(GroupWidgetDirection.VERTICAL, false, false);
    sysIdColumns.addWidget(manipulatorSysId);
    manipulator.addSysIdWidgets(manipulatorSysId);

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

  @Override
  public Command getAutonomousCommand() {
    return new WaitCommand(0.5)
        .andThen(
            auto.getCommand()); // WaitCommand stops the path from going out of control, although
    // the time can probably be reduced further
  }
}
