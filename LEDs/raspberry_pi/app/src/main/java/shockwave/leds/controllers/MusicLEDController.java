package shockwave.leds.controllers;

import java.io.IOException;
import shockwave.leds.audio.AudioProcessor;
import shockwave.leds.canvas.LEDCanvas;

public class MusicLEDController implements LEDController {

  private static final float PITCH_SCALAR = 0.005f;
  private static final float PITCH_MAX = 0.75f;
  private static final float VOLUME_SCALAR = 0.5f;

  private final LEDCanvas canvas;
  private final AudioProcessor processor;

  public MusicLEDController(LEDCanvas canvas, AudioProcessor processor) {
    this.canvas = canvas;
    this.processor = processor;
  }

  @Override
  public void render() {
    float pitch = Math.max(0, Math.min(PITCH_MAX, processor.getPitch() * PITCH_SCALAR));
    float volume = Math.max(0, Math.min(1, processor.getVolume() * VOLUME_SCALAR));
    canvas.fillHSV(pitch, 1, volume);
  }

  @Override
  public boolean isFinished() {
    boolean finished = processor.isFinished();
    if (finished) {
      try {
        processor.close();
      } catch (IOException e) {
        e.printStackTrace();
      }
    }
    return finished;
  }
}
