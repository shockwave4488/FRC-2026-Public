package shockwave.leds.modes.riptide;

import shockwave.leds.Colors;
import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.canvas.LEDCloner;
import shockwave.leds.controllers.FillLEDController;
import shockwave.leds.controllers.SequenceLEDController;
import shockwave.leds.modes.Mode;
import shockwave.leds.riptide.RiptideLEDs;

public class IntookMode implements Mode {

  private static final int BLINK_MILLIS = 200;

  private final RiptideLEDs leds;

  public IntookMode(RiptideLEDs leds) {
    this.leds = leds;
  }

  @Override
  public void set(int arg) {
    LEDCanvas canvas = new LEDCloner(leds.getLeftStrip(), leds.getRightStrip());
    leds.getThread()
        .addController(
            new SequenceLEDController(
                new FillLEDController(canvas, Colors.GOLD).withTimeout(BLINK_MILLIS),
                new FillLEDController(canvas, Colors.BLACK).withTimeout(BLINK_MILLIS),
                new FillLEDController(canvas, Colors.GOLD).withTimeout(BLINK_MILLIS),
                new FillLEDController(canvas, Colors.BLACK).withTimeout(BLINK_MILLIS),
                new FillLEDController(canvas, Colors.GOLD).withTimeout(BLINK_MILLIS),
                leds::done));
  }
}
