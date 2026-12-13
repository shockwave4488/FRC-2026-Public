package shockwave.leds.modes.riptide;

import shockwave.leds.Colors;
import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.canvas.LEDCloner;
import shockwave.leds.canvas.LEDReverser;
import shockwave.leds.controllers.FadeLEDController;
import shockwave.leds.controllers.SequenceLEDController;
import shockwave.leds.controllers.SwipeLEDController;
import shockwave.leds.modes.Mode;
import shockwave.leds.riptide.RiptideLEDs;

public class StartupMode implements Mode {

  private static final int SWIPE_MILLIS = 1000;
  private static final int FADE_MILLIS = 500;

  private final RiptideLEDs leds;

  public StartupMode(RiptideLEDs leds) {
    this.leds = leds;
  }

  @Override
  public void set(int arg) {
    LEDCanvas canvas = new LEDCloner(leds.getLeftStrip(), leds.getRightStrip());
    leds.getThread()
        .addController(
            new SequenceLEDController(
                new SwipeLEDController(canvas, Colors.GOLD, SWIPE_MILLIS),
                new FadeLEDController(canvas, Colors.GOLD, Colors.RED, FADE_MILLIS),
                new SwipeLEDController(
                    new LEDReverser(canvas), Colors.RIPTIDE_LIGHT_BLUE, SWIPE_MILLIS),
                new FadeLEDController(
                    canvas, Colors.RIPTIDE_LIGHT_BLUE, Colors.RIPTIDE_DARK_BLUE, FADE_MILLIS),
                leds::done));
  }
}
