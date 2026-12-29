package frc4488.robot.constants;

import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * The Constants class provides a convenient place for teams to hold robot-wide numerical or boolean
 * constants. This class should not be used for any other purpose. All constants should be declared
 * globally (i.e. public static). Do not put anything functional in this class.
 *
 * <p>It is advised to statically import this class (or one of its inner classes) wherever the
 * constants are needed, to reduce verbosity.
 *
 * <p>Further, this class should only be used for constants that are universal across all of our
 * robots, put robot specifc constants in the correct Constants class in the robotspecifics folder
 *
 * <p>Game-specific constants should go in their respective derived class. The base class is
 * universal.
 */
public class Constants {
  public static final double TAU = Math.PI * 2;
  public static final double ROBOT_LOOP_SECONDS = 0.02;
  public static final double GRAVITY = -9.8;
  public static final double NOMINAL_BATTERY_VOLTAGE = 12;
  public static final boolean RUN_REPLAY = false;
  public static final boolean IS_REPLAY = RobotBase.isSimulation() && RUN_REPLAY;

  public static final class LoggingConstants {
    public static final String USB_LOGGING_PATH = "/U";
    // Expands to /home/lvuser/akit
    public static final String RIO_LOGGING_PATH = Filesystem.getOperatingDirectory() + "/akit";
  }

  public static final class DriveTrainConstants {
    public static final int LEFT_FRONT_PORT = 0;
    public static final int RIGHT_FRONT_PORT = 1;
    public static final int LEFT_BACK_PORT = 2;
    public static final int RIGHT_BACK_PORT = 3;

    public static final double SWERVE_DRIVE_MAX_SPEED = 4.3;
    public static final double SWERVE_DRIVE_MAX_ACCEL = 4.3;
    public static final double SWERVE_ROTATION_MAX_SPEED = 4 * Math.PI;
    public static final double SWERVE_ROTATION_MAX_ACCEL = 4 * Math.PI;

    public static final double SWERVE_DRIVE_ROTATION_P = 0.042;
    public static final double SWERVE_DRIVE_ROTATION_I = 0.001;
    public static final double SWERVE_DRIVE_ROTATION_D = 0.003;
  }

  public static final class OIConstants {
    public static final int DRIVER_CONTROLLER_PORT = 0;
    public static final int BUTTON_BOX_PORT = 1;
    public static final double DEFAULT_CONTROLLER_DEADZONE = 0.3;
    public static final double BIG_CONTROLLER_DEADZONE = 0.6;
    public static final String COAST_BUTTON_ID = "CoastButtonID";
  }

  public static final class VisionConstants {
    public static final double HISTORY_LENGTH_TIME = 5;
    public static final int HISTORY_LENGTH_CAP = 100;
    public static final int HISTORY_LENGTH_MIN = 10;
    public static final double MAX_POSE_VARIANCE_PER = 0.0002;
    public static final double HISTORY_WEIGHT_EXP = 2;
  }
}
