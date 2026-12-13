package shockwave.leds.modes.vortex;

import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.canvas.LEDCloner;
import shockwave.leds.canvas.LEDReverser;
import shockwave.leds.controllers.RainbowLEDController;
import shockwave.leds.modes.Mode;
import shockwave.leds.vortex.VortexLEDs;

public class ClimbingMode implements Mode {

  private static final int RAINBOW_CYCLE_TIME = 500;

  private final VortexLEDs leds;

  public ClimbingMode(VortexLEDs leds) {
    this.leds = leds;
  }

  @Override
  public void set(int arg) {
    LEDCanvas frame = new LEDCloner(leds.getFrameLeftStrip(), leds.getFrameRightStrip());
    LEDCanvas arm = new LEDReverser(new LEDCloner(leds.getArmLeftStrip(), leds.getArmRightStrip()));

    leds.getThread().addController(new RainbowLEDController(arm, RAINBOW_CYCLE_TIME));
    leds.getThread().addController(new RainbowLEDController(frame, RAINBOW_CYCLE_TIME));
    leds.getThread()
        .addController(new RainbowLEDController(leds.getDragonStrip(), RAINBOW_CYCLE_TIME));
  }
}
