package shockwave.leds.controllers.vortex;

import java.io.IOException;
import java.util.stream.IntStream;
import shockwave.leds.audio.AudioProcessor;
import shockwave.leds.controllers.LEDController;
import shockwave.leds.vortex.EQ;

public class MusicEQController implements LEDController {

  private static final float VOLUME_SCALAR = 0.01f;

  private final EQ eq;
  private final AudioProcessor processor;

  public MusicEQController(EQ eq, AudioProcessor processor) {
    this.eq = eq;
    this.processor = processor;
  }

  @Override
  public void render() {
    float[] spectrum = processor.getSpectrum();
    int eqColumnSize = spectrum.length / eq.getWidth();
    for (int column = 0; column < eq.getWidth(); column++) {
      double columnVolume =
          IntStream.range(column * eqColumnSize, (column + 1) * eqColumnSize)
              .mapToDouble(i -> spectrum[i] * i)
              .average()
              .orElse(0);
      eq.setLevel(column, columnVolume * VOLUME_SCALAR);
    }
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
