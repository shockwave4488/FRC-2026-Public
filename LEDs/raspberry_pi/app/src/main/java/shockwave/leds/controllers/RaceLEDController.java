package shockwave.leds.controllers;

import java.util.Arrays;
import java.util.List;

/** Renders LEDControllers in parallel (based on ParallelCommandGroup) */
public class RaceLEDController implements LEDController {

  private final List<LEDController> controllers;

  public RaceLEDController(LEDController... controllers) {
    this.controllers = Arrays.asList(controllers);
  }

  @Override
  public void render() {
    controllers.forEach(LEDController::render);
  }

  @Override
  public boolean isFinished() {
    return controllers.stream().anyMatch(LEDController::isFinished);
  }
}
