package shockwave.leds.riptide;

import edu.wpi.first.networktables.GenericSubscriber;
import edu.wpi.first.networktables.PubSubOption;
import java.io.IOException;
import java.util.function.Function;
import shockwave.leds.LEDs;
import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.canvas.LEDStrip.LEDEffect;
import shockwave.leds.modes.Mode;
import shockwave.leds.modes.riptide.ClimbingMode;
import shockwave.leds.modes.riptide.DisabledMode;
import shockwave.leds.modes.riptide.EnabledMode;
import shockwave.leds.modes.riptide.IntookMode;
import shockwave.leds.modes.riptide.RainbowMode;
import shockwave.leds.modes.riptide.StartupMode;

public class RiptideLEDs extends LEDs {

  public static class TableKeys {
    public static final String SHOULDER_PERCENT = "Shoulder Percent";
    public static final String SHOULDER_CLIMBING_PERCENT = "Shoulder Climbing Percent";
    public static final String EXTENSION_PERCENT = "Extension Percent";
    public static final String MANIPULATOR_PERCENT = "Manipulator Percent";
  }

  private final GenericSubscriber shoulderPercentSub;
  private final GenericSubscriber shoulderClimbingPercentSub;
  private final GenericSubscriber extensionPercentSub;
  private final GenericSubscriber manipulatorPercentSub;
  private final LEDCanvas leftStrip;
  private final LEDCanvas rightStrip;

  public RiptideLEDs(boolean simulation, String robot) throws IOException {
    super(
        simulation,
        robot,
        62,
        LEDEffect.SQUARE.andThen(LEDEffect.colorCorrect(1, 0.45, 0.25)).andThen(LEDEffect.RGB));

    shoulderPercentSub =
        ledTable.getTopic(TableKeys.SHOULDER_PERCENT).genericSubscribe(PubSubOption.periodic(0.02));
    shoulderClimbingPercentSub =
        ledTable
            .getTopic(TableKeys.SHOULDER_CLIMBING_PERCENT)
            .genericSubscribe(PubSubOption.periodic(0.02));
    extensionPercentSub =
        ledTable
            .getTopic(TableKeys.EXTENSION_PERCENT)
            .genericSubscribe(PubSubOption.periodic(0.02));
    manipulatorPercentSub =
        ledTable
            .getTopic(TableKeys.MANIPULATOR_PERCENT)
            .genericSubscribe(PubSubOption.periodic(0.02));

    leftStrip = createStrip("Left", 0, 31, true, true);
    rightStrip = createStrip("Right", 31, 31, true, true);

    createMode(2, StartupMode::new);
    createMode(3, DisabledMode::new);
    createMode(4, EnabledMode::new);
    createMode(7, IntookMode::new);
    createMode(5, ClimbingMode::new);
    createMode(6, RainbowMode::new);
  }

  private void createMode(int id, Function<RiptideLEDs, Mode> mode) {
    createMode(id, () -> mode.apply(this));
  }

  public double getShoulderPercent() {
    return shoulderPercentSub.getDouble(0);
  }

  public double getShoulderClimbingPercent() {
    return shoulderClimbingPercentSub.getDouble(0);
  }

  public double getExtensionPercent() {
    return extensionPercentSub.getDouble(0);
  }

  public double getManipulatorPercent() {
    return manipulatorPercentSub.getDouble(0);
  }

  public LEDCanvas getLeftStrip() {
    return leftStrip;
  }

  public LEDCanvas getRightStrip() {
    return rightStrip;
  }
}
