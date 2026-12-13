package frc4488.robot.robotspecifics;

import org.wpilib.util.Pair;
import org.wpilib.math.controller.PIDController;
import org.wpilib.math.controller.ProfiledPIDController;
import org.wpilib.math.trajectory.TrapezoidProfile;
import org.wpilib.command2.Commands;
import org.wpilib.command2.InstantCommand;
import org.wpilib.command2.button.CommandGenericHID;
import frc4488.lib.BaseRobotContainer;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.lib.controlsystems.DigitalInputTrigger;
import frc4488.lib.devices.Conductor;
import frc4488.lib.logging.LogLevel;
import frc4488.lib.logging.LogManager;
import frc4488.lib.operator.CircularDeadzone;
import frc4488.lib.operator.Controller;
import frc4488.lib.operator.DynamicController;
import frc4488.lib.operator.I2DDeadzoneCalculator;
import frc4488.lib.operator.IDeadzoneCalculator;
import frc4488.lib.operator.SafeController;
import frc4488.lib.operator.SquareDeadzoneCalculator;
import frc4488.lib.preferences.PreferenceDoesNotExistException;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.robot.DemoLevel;
import frc4488.robot.constants.Constants;
import frc4488.robot.constants.Constants.OIConstants;
import frc4488.robot.subsystems.drive.SwerveDrive;
import java.util.function.Supplier;

public abstract class SwerveDriveRobotContainer extends BaseRobotContainer {

  protected enum RotationControls {
    /**
     * Defaults to heading, switches to standard when the start button is pressed. This is the
     * default option.
     */
    DEFAULT_HEADING,
    /** Defaults to standard, switches to heading when the start button is pressed */
    DEFAULT_STANDARD,
    /** Same as DEFAULT_HEADING, but the start button does nothing */
    ALWAYS_HEADING,
    /** Same as DEFAULT_STANDARD, but the start button does nothing */
    ALWAYS_STANDARD,
    /** SwerveDriveRobotContainer will not setup rotation controls */
    NONE;
  }

  protected final DemoLevel demoLevel;
  protected final Conductor conductor;
  protected final SwerveDrive swerve;
  protected final I2DDeadzoneCalculator circularDeadzone;
  protected final I2DDeadzoneCalculator bigCircularDeadzone;
  protected final IDeadzoneCalculator squareDeadzone;
  protected final Controller driverJoystick;
  protected final CommandGenericHID buttonBox;
  protected final AutoPIDControllerContainer autoPidControllers;
  protected final AutoPIDControllerContainer fineAutoPidControllers;

  public SwerveDriveRobotContainer(boolean pigeonGyro, PreferencesParser prefs, LogManager logger) {
    super(prefs, logger);

    demoLevel = DemoLevel.values()[prefs.tryGetValue(prefs::getInt, "DemoLevel", 0)];
    logger.getMainLog().println(LogLevel.INFO, "Demo Level: " + demoLevel);

    circularDeadzone =
        new CircularDeadzone(OIConstants.DEFAULT_CONTROLLER_DEADZONE, value -> value * value);
    bigCircularDeadzone = new CircularDeadzone(OIConstants.BIG_CONTROLLER_DEADZONE, value -> value);
    squareDeadzone = new SquareDeadzoneCalculator(OIConstants.DEFAULT_CONTROLLER_DEADZONE);

    conductor = new Conductor();

    swerve = new SwerveDrive(prefs);
    driverJoystick =
        SafeController.forDemoLevel(
            demoLevel, DynamicController.getXboxOrPlaystation(OIConstants.DRIVER_CONTROLLER_PORT));
    buttonBox = new CommandGenericHID(OIConstants.BUTTON_BOX_PORT);

    autoPidControllers =
        new AutoPIDControllerContainer(
            new PIDController(
                prefs.getDouble("AutoPosPathP"),
                prefs.getDouble("AutoPosPathI"),
                prefs.getDouble("AutoPosPathD")),
            new PIDController(
                prefs.getDouble("AutoPosPathP"),
                prefs.getDouble("AutoPosPathI"),
                prefs.getDouble("AutoPosPathD")),
            new ProfiledPIDController(
                prefs.getDouble("AutoTurnP"),
                prefs.getDouble("AutoTurnI"),
                prefs.getDouble("AutoTurnD"),
                new TrapezoidProfile.Constraints(Constants.TAU, Constants.TAU)));

    AutoPIDControllerContainer fineAutoPidControllers;
    try {
      fineAutoPidControllers =
          new AutoPIDControllerContainer(
              new PIDController(
                  prefs.getDouble("FineAutoPosPathP"),
                  prefs.getDouble("FineAutoPosPathI"),
                  prefs.getDouble("FineAutoPosPathD")),
              new PIDController(
                  prefs.getDouble("FineAutoPosPathP"),
                  prefs.getDouble("FineAutoPosPathI"),
                  prefs.getDouble("FineAutoPosPathD")),
              new ProfiledPIDController(
                  prefs.getDouble("FineAutoTurnP"),
                  prefs.getDouble("FineAutoTurnI"),
                  prefs.getDouble("FineAutoTurnD"),
                  new TrapezoidProfile.Constraints(Constants.TAU, Constants.TAU)));
    } catch (PreferenceDoesNotExistException e) {
      fineAutoPidControllers = autoPidControllers;
    }
    this.fineAutoPidControllers = fineAutoPidControllers;

    swerve.translationRequirement.setDefaultCommand(
        swerve.defaultTranslationCommand(getDriverLeftStickInput()));
    swerve.rotationRequirement.setDefaultCommand(
        swerve.defaultRotationCommand(getDriverRightStickInput()));
  }

  protected void addSubsystems() {
    subsystems.add(swerve);
  }

  protected void configureButtonBindings() {
    super.configureButtonBindings();
    driverJoystick.start().onTrue(new InstantCommand(() -> swerve.toggleRelativeTo()));
  }

  protected void addCoastButton(String coastButtonKey) {
    new DigitalInputTrigger(prefs.getInt(coastButtonKey), "coastButton")
        .get()
        .negate()
        .whileTrue(
            Commands.startEnd(
                    () -> {
                      subsystems.forEach(subsystem -> subsystem.setCoastMode(true));
                    },
                    () -> {
                      subsystems.forEach(subsystem -> subsystem.setCoastMode(false));
                    })
                .ignoringDisable(true));
  }

  protected RotationControls getRotationControls() {
    return RotationControls.DEFAULT_HEADING;
  }

  protected Supplier<Pair<Double, Double>> getDriverRightStickInput() {
    return () ->
        bigCircularDeadzone.deadzone(
            driverJoystick.getRightY() * -1, driverJoystick.getRightX() * -1);
  }

  protected Supplier<Pair<Double, Double>> getDriverLeftStickInput() {
    return () ->
        circularDeadzone.deadzone(driverJoystick.getLeftY() * -1, driverJoystick.getLeftX() * -1);
  }
}
