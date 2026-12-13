package shockwave.leds.modes.riptide;

import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.canvas.LEDCloner;
import shockwave.leds.controllers.RainbowLEDController;
import shockwave.leds.modes.Mode;
import shockwave.leds.riptide.RiptideLEDs;

public class ClimbingMode implements Mode {

  private static final int MIN_RAINBOW_CYCLE_TIME = 300;
  private static final int MAX_RAINBOW_CYCLE_TIME = 700;

  private final RiptideLEDs leds;

  public ClimbingMode(RiptideLEDs leds) {
    this.leds = leds;
  }

  @Override
  public void set(int arg) {
    LEDCanvas canvas = new LEDCloner(leds.getLeftStrip(), leds.getRightStrip());
    leds.getThread()
        .addController(
            new RainbowLEDController(
                canvas,
                () ->
                    (int)
                        (leds.getShoulderClimbingPercent()
                                * (MAX_RAINBOW_CYCLE_TIME - MIN_RAINBOW_CYCLE_TIME)
                            + MIN_RAINBOW_CYCLE_TIME)));
  }
}
