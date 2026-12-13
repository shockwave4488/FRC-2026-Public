package shockwave.leds.controllers;

import shockwave.leds.canvas.LEDCanvas;

public class FillLEDController implements LEDController {

  private final LEDCanvas canvas;
  private final int color;

  public FillLEDController(LEDCanvas canvas, int color) {
    this.canvas = canvas;
    this.color = color;
  }

  @Override
  public void render() {
    canvas.fillRGB(color);
  }
}
