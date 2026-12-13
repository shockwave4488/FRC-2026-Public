package frc4488.robot.subsystems.riptide;

import edu.wpi.first.wpilibj2.command.Command;
import frc4488.robot.commands.LEDs.SetLEDMode;
import frc4488.robot.subsystems.leds.LEDController;
import frc4488.robot.subsystems.leds.LEDMode;
import java.util.function.Function;

public class RiptideLEDModes {
  public static class TableKeys {
    public static final String SHOULDER_PERCENT = "Shoulder Percent";
    public static final String SHOULDER_CLIMBING_PERCENT = "Shoulder Climbing Percent";
    public static final String EXTENSION_PERCENT = "Extension Percent";
    public static final String MANIPULATOR_PERCENT = "Manipulator Percent";
  }

  public static enum Priorities implements Function<LEDController, Command> {
    DISABLED(disabled()),
    STARTUP(startup()),
    ENABLED(enabled()),
    INTOOK(intook()),
    CLIMBING(climbing()),
    MUSIC(false, null),
    RAINBOW(rainbow());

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

  public static LEDMode disabled() {
    return new LEDMode(3);
  }

  public static LEDMode enabled() {
    return new LEDMode(4);
  }

  public static LEDMode intook() {
    return new LEDMode(7);
  }

  public static LEDMode climbing() {
    return new LEDMode(5);
  }

  public static LEDMode rainbow() {
    return new LEDMode(6);
  }
}
