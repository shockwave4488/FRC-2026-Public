package shockwave.leds.modes.riptide;

import shockwave.leds.controllers.RainbowLEDController;
import shockwave.leds.modes.Mode;
import shockwave.leds.riptide.RiptideLEDs;

public class RainbowMode implements Mode {

  private static final int RAINBOW_CYCLE_TIME = 500;

  private final RiptideLEDs leds;

  public RainbowMode(RiptideLEDs leds) {
    this.leds = leds;
  }

  @Override
  public void set(int arg) {
    leds.getThread()
        .addController(new RainbowLEDController(leds.getLeftStrip(), RAINBOW_CYCLE_TIME));
    leds.getThread()
        .addController(new RainbowLEDController(leds.getRightStrip(), RAINBOW_CYCLE_TIME));
  }
}
