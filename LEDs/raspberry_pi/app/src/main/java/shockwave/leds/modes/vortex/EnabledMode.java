package shockwave.leds.modes.vortex;

import shockwave.leds.Colors;
import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.canvas.LEDCloner;
import shockwave.leds.canvas.LEDReverser;
import shockwave.leds.controllers.FadeLEDController;
import shockwave.leds.controllers.MovingGradientLEDController;
import shockwave.leds.controllers.vortex.DragonLEDController;
import shockwave.leds.controllers.vortex.EQController;
import shockwave.leds.modes.Mode;
import shockwave.leds.vortex.VortexLEDs;

public class EnabledMode implements Mode {

  private static final int ARM_GRADIENT_REPEATS = 3;
  private static final double ARM_MIN_FREQ = 1;
  private static final double ARM_MAX_FREQ = 4;
  private static final int DRAGON_FADE_MILLIS = 100;

  private final VortexLEDs leds;

  private DragonLEDController dragonController;
  private boolean angry;

  public EnabledMode(VortexLEDs leds) {
    this.leds = leds;
  }

  @Override
  public void set(int arg) {
    angry = (arg != 0);

    LEDCanvas arm = new LEDReverser(new LEDCloner(leds.getArmLeftStrip(), leds.getArmRightStrip()));

    leds.getLeftEq().setColorRange(Colors.YELLOW, Colors.RED);
    leds.getRightEq().setColorRange(Colors.YELLOW, Colors.RED);
    leds.getThread().addController(new EQController(leds.getLeftEq(), this::getEQLevel));
    leds.getThread().addController(new EQController(leds.getRightEq(), this::getEQLevel));
    leds.getThread()
        .addController(
            new MovingGradientLEDController(
                arm, Colors.RED, 0, ARM_GRADIENT_REPEATS, this::getArmMillis));
    leds.getThread()
        .addController(dragonController = new DragonLEDController(leds.getDragonStrip(), angry));
  }

  private double getEQLevel() {
    return Math.max(leds.getArmPercent(), leds.getClimberPercent());
  }

  private int getArmMillis() {
    if (leds.getClimberPercent() > 0.001) {
      return (int) (1000 / ARM_MAX_FREQ);
    }
    double intakePercent = leds.getIntakePercent();
    double shooterPercent = leds.getShooterPercent();
    double speed =
        (Math.abs(intakePercent) < Math.abs(shooterPercent) ? shooterPercent : intakePercent);
    return (int)
        (1000 / (speed * (ARM_MAX_FREQ - ARM_MIN_FREQ) + (speed >= 0 ? 1 : -1) * ARM_MIN_FREQ));
  }

  @Override
  public boolean onNewArg(int arg) {
    boolean angry = (arg != 0);
    if (this.angry == angry) {
      return true;
    }
    this.angry = angry;

    dragonController.setAngry(angry);

    int startColor = DragonLEDController.MAIN_NORMAL;
    int endColor = DragonLEDController.MAIN_ANGRY;
    if (!angry) {
      int temp = startColor;
      startColor = endColor;
      endColor = temp;
    }
    // Gets added after the DragonController, so this "overrides" it temporarily
    leds.getThread()
        .addController(
            new FadeLEDController(leds.getDragonStrip(), startColor, endColor, DRAGON_FADE_MILLIS));

    return true;
  }
}
