package frc4488.robot;

import frc4488.lib.IRobotContainer;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.logging.LogLevel;
import frc4488.lib.logging.LogManager;
import frc4488.lib.preferences.PreferenceDoesNotExistException;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.robot.robotspecifics.bareroborio.BareRoboRIORobotContainer;
import frc4488.robot.robotspecifics.invalid.InvalidRobotContainer;
import frc4488.robot.robotspecifics.swerve.SwervyRobotContainer;
import java.util.Collections;
import java.util.HashMap;
import java.util.Map;
import java.util.function.BiFunction;

public class RobotSelector {
  public static final Map<String, BiFunction<PreferencesParser, LogManager, IRobotContainer>>
      ROBOTS;

  static {
    Map<String, BiFunction<PreferencesParser, LogManager, IRobotContainer>> robots =
        new HashMap<>();
    robots.put("Swerve", SwervyRobotContainer::new);
    robots.put("BareRoboRIO", BareRoboRIORobotContainer::new);
    ROBOTS = Collections.unmodifiableMap(robots);
  }

  private final PreferencesParser prefs;
  private final LogManager logger;
  private final String robotName;

  public RobotSelector(PreferencesParser prefs, LogManager logger) {
    this.prefs = prefs;
    this.logger = logger;

    String name;
    try {
      name = prefs.getString("RobotName");
    } catch (PreferenceDoesNotExistException e) {
      name = "Invalid";
    }
    robotName = name;
    LeveledSmartDashboard.HIGH.putString("Selected Robot", robotName);
  }

  public IRobotContainer getRobot() {
    BiFunction<PreferencesParser, LogManager, IRobotContainer> robot = ROBOTS.get(robotName);
    if (robot == null) {
      logger.getMainLog().println(LogLevel.ERROR_CONSOLE, "Invalid RobotName value in prefs!");
      return new InvalidRobotContainer(prefs, logger);
    }
    return robot.apply(prefs, logger);
  }
}
