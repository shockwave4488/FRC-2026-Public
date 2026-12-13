package frc4488.robot.commands.LEDs;

import org.wpilib.system.Timer;
import org.wpilib.command2.Command;
import frc4488.robot.subsystems.leds.LEDController;
import frc4488.robot.subsystems.leds.LEDMode;

public class FlashLEDs extends Command {
  private final LEDController ledController;
  private final LEDMode flashMode;
  private final double duration;
  private LEDMode previousMode;
  private double startTime;

  public FlashLEDs(LEDController ledController, LEDMode mode, double durationSeconds) {
    this.ledController = ledController;
    this.flashMode = mode;
    this.duration = durationSeconds;
    addRequirements(ledController);
  }

  @Override
  public void initialize() {
    previousMode = ledController.getMode();
    startTime = Timer.getTimestamp();
    ledController.setMode(flashMode);
  }

  @Override
  public boolean isFinished() {
    return Timer.getTimestamp() - startTime > duration;
  }

  @Override
  public void end(boolean interrupted) {
    ledController.setMode(previousMode);
  }

  @Override
  public boolean runsWhenDisabled() {
    return true;
  }
}
