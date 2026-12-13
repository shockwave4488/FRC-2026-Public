package shockwave.leds.controllers.riptide;

import java.util.ArrayList;
import java.util.List;
import java.util.ListIterator;
import shockwave.leds.Colors;
import shockwave.leds.Util;
import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.controllers.LEDController;

public class RiptideLEDController implements LEDController {

  private static final double WAVE_CHANCE = 0.025;
  private static final double RIPTIDE_CHANCE = 0.2;

  private static final double WAVE_MIN_VELOCITY = 0.2;
  private static final double WAVE_MAX_VELOCITY = 0.3;
  private static final double WAVE_MIN_STRENGTH = 0.9;
  private static final double WAVE_MAX_STRENGTH = 1.1;
  private static final double RIPTIDE_MIN_VELOCITY = 0.6;
  private static final double RIPTIDE_MAX_VELOCITY = 0.8;
  private static final double RIPTIDE_MIN_STRENGTH = 1.5;
  private static final double RIPTIDE_MAX_STRENGTH = 1.8;

  private static final double SPEED_DAMPING = 0.998;
  private static final double STRENGTH_DAMPING = 0.998;
  private static final int TAIL_LENGTH = 40;

  private static record Wave(double pos, double velocity, double strength) {}

  private final LEDCanvas canvas;
  private final List<Wave> waves;

  public RiptideLEDController(LEDCanvas canvas) {
    this.canvas = canvas;
    this.waves = new ArrayList<>();
  }

  @Override
  public void render() {
    canvas.fillRGB(Colors.RIPTIDE_DARK_BLUE);

    for (ListIterator<Wave> waves = this.waves.listIterator(); waves.hasNext(); ) {
      Wave wave = waves.next();
      int wavePos = (int) Math.round(wave.pos);

      if (wavePos >= 0 && wavePos < canvas.getNumLeds()) {
        canvas.setRGB(
            wavePos,
            LEDController.interpolateColor(
                canvas.getColor(wavePos).getRGB(), Colors.WHITE, (float) wave.strength));
      }
      int tailLength = (int) Math.round(TAIL_LENGTH * Math.abs(wave.velocity));
      for (int i = 1; i <= tailLength; i++) {
        int pixel = wavePos + i * (int) -Math.signum(wave.velocity);
        if (pixel < 0 || pixel >= canvas.getNumLeds()) {
          continue;
        }
        canvas.setRGB(
            pixel,
            LEDController.interpolateColor(
                canvas.getColor(pixel).getRGB(),
                Colors.RIPTIDE_LIGHT_BLUE,
                (1 - (float) i / tailLength) * (float) wave.strength));
      }

      if (wave.pos >= canvas.getNumLeds()) {
        if (Math.random() < RIPTIDE_CHANCE) {
          waves.set(
              new Wave(
                  canvas.getNumLeds() - 1,
                  -Util.rand(RIPTIDE_MIN_VELOCITY, RIPTIDE_MAX_VELOCITY),
                  Util.rand(RIPTIDE_MIN_STRENGTH, RIPTIDE_MAX_STRENGTH)));
        } else {
          waves.remove();
        }
      } else if (wave.pos < -tailLength) {
        waves.remove();
      } else {
        waves.set(
            new Wave(
                wave.pos + wave.velocity,
                wave.velocity * SPEED_DAMPING,
                wave.strength * STRENGTH_DAMPING));
      }
    }

    if (Math.random() < WAVE_CHANCE) {
      waves.add(
          0,
          new Wave(
              0,
              Util.rand(WAVE_MIN_VELOCITY, WAVE_MAX_VELOCITY),
              Util.rand(WAVE_MIN_STRENGTH, WAVE_MAX_STRENGTH)));
    }
  }
}
