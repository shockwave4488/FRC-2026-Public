package shockwave.leds.modes.riptide;

import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.canvas.LEDCloner;
import shockwave.leds.canvas.LEDManager;
import shockwave.leds.canvas.LEDReverser;
import shockwave.leds.controllers.SeismicLEDController;
import shockwave.leds.controllers.riptide.ArmLEDController;
import shockwave.leds.controllers.riptide.ManipulatorLEDController;
import shockwave.leds.modes.Mode;
import shockwave.leds.riptide.RiptideLEDs;

public class EnabledMode implements Mode {

  private final RiptideLEDs leds;

  public EnabledMode(RiptideLEDs leds) {
    this.leds = leds;
  }

  @Override
  public void set(int arg) {
    LEDCanvas both = new LEDCloner(leds.getLeftStrip(), leds.getRightStrip());
    LEDManager bothManager = new LEDManager(both);
    LEDCanvas bottom = bothManager.newSection().takeRange(0, both.getNumLeds() / 4).build();
    LEDCanvas center =
        bothManager.newSection().takeRangeLen(both.getNumLeds() / 4, both.getNumLeds() / 2).build();
    LEDCanvas top = bothManager.newSectionFromRemaining(false);

    leds.getThread().addController(new SeismicLEDController(center));
    leds.getThread().addController(new ArmLEDController(bottom, leds));
    leds.getThread().addController(new ManipulatorLEDController(new LEDReverser(top), leds));
  }
}
