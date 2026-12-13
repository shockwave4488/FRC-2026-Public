package shockwave.leds.vortex;

import edu.wpi.first.networktables.GenericSubscriber;
import edu.wpi.first.networktables.PubSubOption;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.function.Function;
import java.util.function.UnaryOperator;
import shockwave.leds.LEDs;
import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.canvas.LEDConcat;
import shockwave.leds.canvas.LEDFill;
import shockwave.leds.canvas.LEDManager;
import shockwave.leds.canvas.LEDReverser;
import shockwave.leds.canvas.LEDStrip;
import shockwave.leds.canvas.LEDStrip.LEDEffect;
import shockwave.leds.modes.Mode;
import shockwave.leds.modes.vortex.ClimbingMode;
import shockwave.leds.modes.vortex.EnabledMode;
import shockwave.leds.modes.vortex.FireBreathingDragonMode;
import shockwave.leds.modes.vortex.StartupMode;
import shockwave.leds.modes.vortex.VortexMusicMode;

public class VortexLEDs extends LEDs {

  public static class TableKeys {
    public static final String ARM_PERCENT = "Arm Percent";
    public static final String CLIMBER_PERCENT = "Climber Percent";
    public static final String INTAKE_PERCENT = "Intake Percent";
    public static final String SHOOTER_PERCENT = "Shooter Percent";
  }

  private static LEDCanvas unwindEq(LEDCanvas canvas, int height) {
    if (canvas.getNumLeds() % height != 0) {
      throw new IllegalArgumentException("This canvas isn't a multiple of the height!");
    }

    LEDManager manager = new LEDManager(canvas);
    List<LEDCanvas> columns = new ArrayList<>();
    for (int i = 0; i < canvas.getNumLeds(); i += height) {
      LEDCanvas column = manager.newSection().takeRangeLen(i, height).build();
      if ((i / height) % 2 == 1) {
        column = new LEDReverser(column);
      }
      columns.add(column);
    }
    return new LEDConcat(columns.toArray(LEDCanvas[]::new));
  }

  private static LEDCanvas compressEq(LEDCanvas canvas, int height) {
    if (canvas.getNumLeds() % height != 0) {
      throw new IllegalArgumentException("This canvas isn't a multiple of the height!");
    }

    LEDManager manager = new LEDManager(canvas);
    List<LEDCanvas> columns = new ArrayList<>();
    for (int i = 0; i < canvas.getNumLeds(); i += height) {
      LEDCanvas column = manager.newSection().takeRangeLen(i, height).build();
      columns.add(new LEDFill(column));
    }
    return new LEDConcat(columns.toArray(LEDCanvas[]::new));
  }

  private final GenericSubscriber armPercentSub;
  private final GenericSubscriber climberPercentSub;
  private final GenericSubscriber intakePercentSub;
  private final GenericSubscriber shooterPercentSub;
  private final LEDCanvas frameLeftStrip;
  private final LEDCanvas frameRightStrip;
  private final LEDCanvas dragonStrip;
  private final LEDCanvas armLeftStrip;
  private final LEDCanvas armRightStrip;
  private final EQ leftEq;
  private final EQ rightEq;
  private final LEDCanvas leftEqCompressed;
  private final LEDCanvas rightEqCompressed;

  public VortexLEDs(boolean simulation, String robot) throws IOException {
    super(
        simulation,
        robot,
        143,
        LEDEffect.SQUARE.andThen(LEDEffect.colorCorrect(1, 0.45, 0.25)).andThen(LEDEffect.GRB));

    armPercentSub =
        ledTable.getTopic(TableKeys.ARM_PERCENT).genericSubscribe(PubSubOption.periodic(0.02));
    climberPercentSub = ledTable.getTopic(TableKeys.CLIMBER_PERCENT).genericSubscribe();
    intakePercentSub = ledTable.getTopic(TableKeys.INTAKE_PERCENT).genericSubscribe();
    shooterPercentSub =
        ledTable.getTopic(TableKeys.SHOOTER_PERCENT).genericSubscribe(PubSubOption.periodic(0.02));

    frameLeftStrip =
        createStrip(
            "Frame Left",
            0,
            35,
            6,
            -6,
            canvas -> unwindEq(new LEDConcat(LEDStrip.nullStrip(1), canvas), 6),
            UnaryOperator.identity());
    frameRightStrip =
        createStrip(
            "Frame Right", 35, 36, 6, -6, canvas -> unwindEq(canvas, 6), UnaryOperator.identity());
    dragonStrip = createStrip("Dragon", 71, 26, false, false);
    armLeftStrip = createStrip("Arm Left", 97, 23, true, true);
    armRightStrip = createStrip("Arm Right", 120, 23, true, true);

    leftEq = new EQ(6, 6, frameLeftStrip);
    rightEq = new EQ(6, 6, frameRightStrip);

    leftEqCompressed = compressEq(frameLeftStrip, 6);
    rightEqCompressed = compressEq(frameRightStrip, 6);

    createMode(1, VortexMusicMode::new); // Overrides the default MusicMode
    createMode(2, StartupMode::new);
    createMode(3, FireBreathingDragonMode::new);
    createMode(4, EnabledMode::new);
    createMode(5, ClimbingMode::new);
  }

  private void createMode(int id, Function<VortexLEDs, Mode> mode) {
    createMode(id, () -> mode.apply(this));
  }

  public double getArmPercent() {
    return armPercentSub.getDouble(0);
  }

  public double getClimberPercent() {
    return climberPercentSub.getDouble(0);
  }

  public double getIntakePercent() {
    return intakePercentSub.getDouble(0);
  }

  public double getShooterPercent() {
    return shooterPercentSub.getDouble(0);
  }

  public LEDCanvas getFrameLeftStrip() {
    return frameLeftStrip;
  }

  public LEDCanvas getFrameRightStrip() {
    return frameRightStrip;
  }

  public LEDCanvas getDragonStrip() {
    return dragonStrip;
  }

  public LEDCanvas getArmLeftStrip() {
    return armLeftStrip;
  }

  public LEDCanvas getArmRightStrip() {
    return armRightStrip;
  }

  public EQ getLeftEq() {
    return leftEq;
  }

  public EQ getRightEq() {
    return rightEq;
  }

  public LEDCanvas getLeftEqCompressed() {
    return leftEqCompressed;
  }

  public LEDCanvas getRightEqCompressed() {
    return rightEqCompressed;
  }
}
