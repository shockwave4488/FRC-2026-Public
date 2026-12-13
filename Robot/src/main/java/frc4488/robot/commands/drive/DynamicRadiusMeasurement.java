package frc4488.robot.commands.drive;

import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc4488.lib.drive.SwerveModuleParameters.ModulePosition;
import frc4488.lib.math.RobotParameters;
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

  public static Command wheelRadiusCharacterization(
      SwerveDrive drive, RobotParameters robotParams) {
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
                    }),

                // Turn in place, accelerating up to full speed
                Commands.run(
                    () -> {
                      double speed = limiter.calculate(WHEEL_RADIUS_MAX_VELOCITY);
                      drive.assignModuleStates(0.0, 0.0, speed, DriveRelativeTo.ROBOT);
                    },
                    drive.driveRequirement,
                    drive.rotationRequirement))
            .until(() -> measurementTaken.get()),

        // Measurement sequence
        Commands.sequence(
            // Wait for modules to fully orient before starting measurement
            Commands.waitSeconds(1.0),

            // Record starting measurement
            Commands.runOnce(
                () -> {
                  for (ModulePosition pos : ModulePosition.values()) {
                    state.positions.put(
                        pos, drive.getModule(pos).getPosition().value().distanceMeters);
                  }
                  state.lastAngle = drive.getGyroYaw();
                  state.gyroDelta = 0.0;
                }),

            // Update gyro delta
            Commands.run(
                    () -> {
                      var rotation = drive.getGyroYaw();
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
                      double wheelDelta = 0.0;
                      for (ModulePosition pos : ModulePosition.values()) {
                        double distanceMeters =
                            drive.getModule(pos).getPosition().value().distanceMeters;
                        wheelDelta += Math.abs(distanceMeters - state.positions.get(pos)) / 4.0;
                      }

                      wheelDelta /= robotParams.WheelRadius;

                      double driveBaseRadius =
                          drive.getModule(ModulePosition.BACK_RIGHT).getLocation().getNorm();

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
