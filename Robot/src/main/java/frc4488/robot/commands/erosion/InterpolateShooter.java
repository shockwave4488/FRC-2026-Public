package frc4488.robot.commands.erosion;

import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj2.command.Command;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.robot.constants.Constants2026.FieldConstants;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.erosion.Shooter;

public class InterpolateShooter extends Command {
  private final Shooter shooter;
  private final SwerveDrive swerve;
  private static final String DASHBOARD_PREFIX = "InterpolateShooter/";

  public InterpolateShooter(Shooter shooter, SwerveDrive swerve) {
    this.shooter = shooter;
    this.swerve = swerve;
    addRequirements(shooter);
  }

  @Override
  public void execute() {
    // distance from odometry is pull in
    final double distFromHub = distanceToHub();
    // the speed of the flywheel is set using distance
    setFlywheelSpeed(distFromHub);
    // the hood angle is set using that same distance
    setHoodAngle(distFromHub);
  }

  private void setFlywheelSpeed(double distFromHub) {
    final double speed = shooter.getRPMFromHubDistance(distFromHub);
    LeveledSmartDashboard.HIDDEN.putNumber(DASHBOARD_PREFIX + "Flywheel_speed", speed);
    shooter.setRPM(speed);
  }

  private void setHoodAngle(double distFromHub) {
    final double hoodAngle = shooter.getHoodDegreesFromHubDistance(distFromHub);
    LeveledSmartDashboard.HIDDEN.putNumber(DASHBOARD_PREFIX + "Hood_Angle", hoodAngle);
    shooter.setHoodPosition(Rotation2d.fromDegrees(hoodAngle));
  }

  private double distanceToHub() {
    final double distanceToHub =
        swerve.getOdometry().getTranslation().getDistance(FieldConstants.Hub.CENTER.getPos());
    LeveledSmartDashboard.HIDDEN.putNumber(DASHBOARD_PREFIX + "Distance_From_Hub", distanceToHub);
    return distanceToHub;
  }
}
