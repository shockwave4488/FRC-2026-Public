package frc4488.robot.subsystems.vortex;

import edu.wpi.first.wpilibj2.command.Command;
import frc4488.robot.commands.LEDs.SetLEDMode;
import frc4488.robot.subsystems.leds.LEDController;
import frc4488.robot.subsystems.leds.LEDMode;
import java.util.function.Function;

public class VortexLEDModes {
  public static class TableKeys {
    public static final String ARM_PERCENT = "Arm Percent";
    public static final String CLIMBER_PERCENT = "Climber Percent";
    public static final String INTAKE_PERCENT = "Intake Percent";
    public static final String SHOOTER_PERCENT = "Shooter Percent";
  }

  public static enum Priorities implements Function<LEDController, Command> {
    DISABLED(idle()),
    STARTUP(startup()),
    ENABLED(enabled(false)),
    ARM_ACTIVE(enabled(true)),
    CLIMBING(climbing()),
    MUSIC(false, null),
    // Toggled via a switch on the dashboard, so this isolates it from the CLIMBING logic
    RAINBOW(climbing());

    private final boolean isModeFinal;
    private LEDMode mode;

    private Priorities(boolean isModeFinal, LEDMode mode) {
      this.isModeFinal = isModeFinal;
      this.mode = mode;
    }

    private Priorities(LEDMode mode) {
      this(true, mode);
    }

    public void setMode(LEDMode mode) {
      if (isModeFinal) {
        throw new UnsupportedOperationException(
            "The LED mode priority " + this + " doesn't support changing modes");
      }
      this.mode = mode;
    }

    @Override
    public Command apply(LEDController controller) {
      return new SetLEDMode(controller, mode);
    }
  }

  public static LEDMode startup() {
    return new LEDMode(2);
  }

  public static LEDMode idle() {
    return new LEDMode(3);
  }

  /**
   * @param angry Changes the dragon to be red
   */
  public static LEDMode enabled(boolean angry) {
    return new LEDMode(4, angry ? 1 : 0);
  }

  public static LEDMode climbing() {
    return new LEDMode(5);
  }
}
