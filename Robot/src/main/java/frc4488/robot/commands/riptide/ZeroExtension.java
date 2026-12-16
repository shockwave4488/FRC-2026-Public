package frc4488.robot.commands.riptide;

import edu.wpi.first.wpilibj2.command.Command;
import frc4488.robot.subsystems.riptide.Arm;

public class ZeroExtension extends Command {
  private static final int MIN_COUNT_CURRENT_CYCLES = 4;
  private static final int CYCLES_CURRENT_LIMIT = 30;
  private static final double TIMEOUT = 1;

  private int currentLimitHitCounter;
  private final Arm arm;

  private ZeroExtension(Arm arm) {
    this.arm = arm;
    addRequirements(arm);
  }

  @Override
  public void initialize() {
    currentLimitHitCounter = 0;
    arm.setIsInZeroingMode(true);
  }

  @Override
  public void execute() {
    if (arm.getExtensionMotorStatorCurrent() > CYCLES_CURRENT_LIMIT) {
      currentLimitHitCounter++;
    } else {
      currentLimitHitCounter = 0;
    }
    if (currentLimitHitCounter > MIN_COUNT_CURRENT_CYCLES || arm.getExtensionHallEffect()) {
      arm.zeroExtension();
    }
  }

  @Override
  public void end(boolean interrupted) {
    arm.setIsInZeroingMode(false);
  }

  @Override
  public boolean isFinished() {
    return arm.getIsExtensionZeroed();
  }

  public static Command create(Arm arm) {
    return new ZeroExtension(arm).withTimeout(TIMEOUT);
  }
}
