package shockwave.leds.modes;

import shockwave.leds.LEDs;
import shockwave.leds.canvas.LEDStrip;
import shockwave.leds.controllers.FillLEDController;

public class FillMode implements Mode {

  private final LEDs leds;

  public FillMode(LEDs leds) {
    this.leds = leds;
  }

  @Override
  public void set(int arg) {
    for (LEDStrip strip : leds.getStrips()) {
      leds.getThread().addController(new FillLEDController(strip, arg));
    }
  }
}
