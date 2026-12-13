package shockwave.leds.controllers.riptide;

import shockwave.leds.Colors;
import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.controllers.LEDController;
import shockwave.leds.riptide.RiptideLEDs;

public class ArmLEDController implements LEDController {

  private final LEDCanvas canvas;
  private final RiptideLEDs leds;

  public ArmLEDController(LEDCanvas canvas, RiptideLEDs leds) {
    this.canvas = canvas;
    this.leds = leds;
  }

  @Override
  public void render() {
    canvas.fillRGB(Colors.BLACK);
    canvas.rangeRGB(
        0,
        (int) ((leds.getExtensionPercent() * 0.8 + 0.2) * canvas.getNumLeds()),
        LEDController.interpolateColor(Colors.RED, Colors.GOLD, (float) leds.getShoulderPercent()));
  }
}
