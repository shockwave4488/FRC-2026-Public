package shockwave.leds.controllers;

import java.util.function.IntSupplier;
import shockwave.leds.canvas.LEDCanvas;

public class RainbowLEDController implements LEDController {

  private final LEDCanvas canvas;
  private final IntSupplier millis;
  private double progress;

  public RainbowLEDController(LEDCanvas canvas, IntSupplier millis) {
    this.canvas = canvas;
    this.millis = millis;
  }

  public RainbowLEDController(LEDCanvas canvas, int millis) {
    this(canvas, () -> millis);
  }

  @Override
  public void render() {
    for (int i = 0; i < canvas.getNumLeds(); i++) {
      canvas.setHSV(i, (float) i / canvas.getNumLeds() + (float) progress, 1, 1);
    }
    progress += LEDController.getProgressInc(millis.getAsInt());
  }
}
