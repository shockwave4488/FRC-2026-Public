package shockwave.leds.modes.riptide;

import shockwave.leds.controllers.riptide.RiptideLEDController;
import shockwave.leds.modes.Mode;
import shockwave.leds.riptide.RiptideLEDs;

public class DisabledMode implements Mode {

  private final RiptideLEDs leds;

  public DisabledMode(RiptideLEDs leds) {
    this.leds = leds;
  }

  @Override
  public void set(int arg) {
    leds.getThread().addController(new RiptideLEDController(leds.getLeftStrip()));
    leds.getThread().addController(new RiptideLEDController(leds.getRightStrip()));
  }
}
