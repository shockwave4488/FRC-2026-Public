package frc4488.robot.commands.drive;

import org.wpilib.math.filter.SlewRateLimiter;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.util.Units;
import org.wpilib.command2.Command;
import org.wpilib.command2.Commands;
import frc4488.lib.drive.SwerveModuleParameters;
import frc4488.lib.drive.SwerveModuleParameters.ModulePosition;
import frc4488.lib.math.RobotParameters;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.robot.Robot;
import frc4488.robot.constants.Constants;
import frc4488.robot.subsystems.drive.DriveRelativeTo;
import frc4488.robot.subsystems.drive.SwerveDrive;
import java.text.DecimalFormat;
import java.text.NumberFormat;
import java.util.HashMap;
import java.util.Map;
import java.util.concurrent.atomic.AtomicBoolean;

public class DynamicRadiusMeasurement {
  private static final double WHEEL_RADIUS_RAMP_RATE = 1.0;
  private static final double WHEEL_RADIUS_MAX_VELOCITY = 3.0;

  public static Command wheelRadiusCharacterization(SwerveDrive drive, PreferencesParser prefs) {
    RobotParameters robotParams = RobotParameters.fromPrefs(prefs);
    SwerveModuleParameters moduleParams[] =
        SwerveModuleParameters.getAllFromJson(prefs.getJsonObject("SwerveParameters"), robotParams);
    SlewRateLimiter limiter = new SlewRateLimiter(WHEEL_RADIUS_RAMP_RATE);
    WheelRadiusCharacterizationState state = new WheelRadiusCharacterizationState();

    AtomicBoolean measurementTaken = new AtomicBoolean(false);

    return Commands.parallel(
        // Drive control sequence
        Commands.sequence(
                // Reset acceleration limiter
                Commands.runOnce(
                    () -> {
                      limiter.reset(0.0);
                      drive.setRelativeTo(DriveRelativeTo.ROBOT);
                    }),

                // Turn in place, accelerating up to full speed
                Commands.run(
                    () -> {
                      double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                      drive.setRotation(speed);
                    },
                    drive.translationRequirement,
                    drive.rotationRequirement))
            .until(() -> measurementTaken.get()),

        // Measurement sequence
        Commands.sequence(
            // Wait for modules to fully orient before starting measurement
            Commands.waitSeconds(1.0),

            // Record starting measurement
            Commands.runOnce(
                () -> {
                  for (SwerveModuleParameters module : moduleParams) {
                    state.positions.put(module.Position, drive.getDrivePosition(module.Position));
                  }
                  state.lastAngle = drive.getHeading();
                  state.gyroDelta = 0.0;
                }),

            // Update gyro delta
            Commands.run(
                    () -> {
                      var rotation = drive.getHeading();
                      state.gyroDelta +=
                          Math.abs(((Rotation2d) rotation).minus(state.lastAngle).getRadians());
                      state.lastAngle = (Rotation2d) rotation;
                    })
                .until(
                    () -> {
                      return state.gyroDelta >= 3 * Constants.TAU;
                    })
                .finallyDo(
                    () -> {
                      drive.setRelativeTo(DriveRelativeTo.GYRO);
                      double wheelDelta = 0.0;
                      for (ModulePosition pos : ModulePosition.values()) {
                        double distanceMeters = drive.getDrivePosition(pos);
                        wheelDelta += Math.abs(distanceMeters - state.positions.get(pos)) / 4.0;
                      }

                      double driveBaseRadius = Math.hypot(moduleParams[0].X, moduleParams[0].Y);

                      double wheelRadius = (state.gyroDelta * driveBaseRadius) / wheelDelta;

                      NumberFormat formatter = new DecimalFormat("#0.000");
                      Robot.getConsole()
                          .println("********** Wheel Radius Characterization Results **********");
                      Robot.getConsole()
                          .println("\tWheel Delta: " + formatter.format(wheelDelta) + " radians");
                      Robot.getConsole()
                          .println(
                              "\tGyro Delta: " + formatter.format(state.gyroDelta) + " radians");
                      Robot.getConsole()
                          .println(
                              "\tWheel Radius: "
                                  + formatter.format(wheelRadius)
                                  + " meters, "
                                  + formatter.format(Units.metersToInches(wheelRadius))
                                  + " inches");
                      measurementTaken.set(true);
                    })));
  }

  private static class WheelRadiusCharacterizationState {
    Map<ModulePosition, Double> positions = new HashMap<>();
    Rotation2d lastAngle = new Rotation2d();
    double gyroDelta = 0.0;
  }
}
