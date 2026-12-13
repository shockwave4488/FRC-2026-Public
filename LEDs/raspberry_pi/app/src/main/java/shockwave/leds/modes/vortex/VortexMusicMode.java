package shockwave.leds.modes.vortex;

import shockwave.leds.audio.AudioProcessor;
import shockwave.leds.canvas.LEDCloner;
import shockwave.leds.controllers.vortex.MusicEQController;
import shockwave.leds.modes.MusicMode;
import shockwave.leds.vortex.EQ;
import shockwave.leds.vortex.VortexLEDs;

public class VortexMusicMode extends MusicMode {

  private final VortexLEDs leds;

  public VortexMusicMode(VortexLEDs leds) {
    super(leds);
    this.leds = leds;
  }

  @Override
  protected void set(AudioProcessor processor) {
    super.set(processor);

    // Gets added last, so this "overrides" MusicMode for the frame strips
    EQ eq = new EQ(6, 6, new LEDCloner(leds.getFrameLeftStrip(), leds.getFrameRightStrip()));
    leds.getThread().addController(new MusicEQController(eq, processor));
  }
}
