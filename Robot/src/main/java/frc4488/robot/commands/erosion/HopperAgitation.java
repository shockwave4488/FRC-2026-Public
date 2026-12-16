package frc4488.robot.commands.erosion;

import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import frc4488.robot.subsystems.erosion.Intake;
import frc4488.robot.subsystems.erosion.Intake.RollerSpeed;

public class HopperAgitation extends Command {

  private final Intake intake;

  public HopperAgitation(Intake intake) {
    this.intake = intake;

    addRequirements(intake.hopperRequirement, intake.rollerRequirement);
  }

  private void alternateHopper(double timestamp, double inTime, double outTime) {
    if (timestamp % (inTime + outTime) < inTime) {
      intake.hopperPercentOverride(-0.3);
    } else {
      intake.hopperPercentOverride(0.3);
    }
  }

  @Override
  public void execute() {
    alternateHopper(Timer.getTimestamp(), 0.5, 0.5);
    intake.setRollerSpeed(RollerSpeed.MediumSpeed);
  }
}
