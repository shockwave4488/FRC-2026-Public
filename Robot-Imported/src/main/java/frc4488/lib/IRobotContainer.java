package frc4488.lib;

import org.wpilib.command2.Command;

public interface IRobotContainer {
  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand();

  /** Used to run the updateInputs() function in each subsystem */
  public void updateInputs();

  /** Used to run the disabledPeriodic() function in each subsystem */
  public void disabledPeriodic();

  /** Used to run the uponStart() function in each subsystem */
  public void runOnStart();

  /** Used to run the uponStop() function in each subsystem */
  public void runOnStop();

  /** Used to run the zeroSensors() function in each subsystem */
  public void runZeroSensors();

  /** Used to run the postCommandScheduler() function in each subsystem */
  public void runPostCommandScheduler();
}
