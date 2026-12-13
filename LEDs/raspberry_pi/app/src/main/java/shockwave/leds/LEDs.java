package shockwave.leds;

import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableEntry;
import edu.wpi.first.networktables.NetworkTableEvent;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.EnumSet;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.Function;
import java.util.function.Supplier;
import java.util.function.UnaryOperator;
import shockwave.leds.canvas.LEDCanvas;
import shockwave.leds.canvas.LEDManager;
import shockwave.leds.canvas.LEDStrip;
import shockwave.leds.canvas.LEDStrip.LEDEffect;
import shockwave.leds.controllers.LEDControllerThread;
import shockwave.leds.modes.FillMode;
import shockwave.leds.modes.Mode;
import shockwave.leds.modes.MusicMode;
import shockwave.leds.riptide.RiptideLEDs;
import shockwave.leds.vortex.VortexLEDs;

public class LEDs {

  public static void main(String[] args) throws IOException {
    boolean simulation = args.length > 0 && args[0].equals("simulation");
    // Change IP to your computer to test in simulation
    NetworkTableInstance.getDefault().setServer("10.44.88.2", 5810);
    NetworkTableInstance.getDefault().startClient4("LEDs");

    Path robotFile = Path.of((simulation ? "simulation/leds/" : "") + "robot.txt");
    if (simulation) {
      Files.createDirectories(robotFile.getParent());
    }
    String robotFileContents = Files.exists(robotFile) ? Files.readString(robotFile) : null;

    NetworkTableInstance.getDefault()
        .addListener(
            NetworkTableInstance.getDefault().getTable(TableKeys.TABLE).getTopic(TableKeys.ROBOT),
            EnumSet.of(NetworkTableEvent.Kind.kValueAll, NetworkTableEvent.Kind.kImmediate),
            event -> {
              if (event.valueData.value.isString()
                  && !event.valueData.value.getString().equals(robotFileContents)) {
                try {
                  Files.writeString(robotFile, event.valueData.value.getString());
                } catch (IOException e) {
                  e.printStackTrace();
                }
                System.out.println("Robot name changed, restarting ...");
                System.exit(0);
              }
            });

    if (robotFileContents == null) {
      System.out.println("Robot name is unknown, waiting ...");
      while (true) {}
    } else {
      LEDs leds =
          switch (robotFileContents) {
            case "Vortex" -> new VortexLEDs(simulation, robotFileContents);
            case "Riptide" -> new RiptideLEDs(simulation, robotFileContents);
            default -> null;
          };
      if (leds == null) {
        System.out.println("Invalid robot name '" + robotFileContents + "', waiting ...");
        while (true) {}
      } else {
        leds.start();
      }
    }
  }

  protected final boolean simulation;
  protected final String robot;
  protected final int numLeds;

  protected final NetworkTable ledTable;
  private final NetworkTableEntry doneEntry;
  private final NetworkTableEntry musicShift;
  private final NetworkTableEntry musicSpeed;

  private final List<LEDStrip> strips;
  private final LEDManager realManager;

  private final LEDControllerThread thread;

  private final Map<Integer, Supplier<Mode>> modes;
  private int currentModeId;
  private Mode currentMode;

  public LEDs(boolean simulation, String robot, int numLeds, LEDEffect coloring)
      throws IOException {
    this.simulation = simulation;
    this.robot = robot;
    this.numLeds = numLeds;

    ledTable = NetworkTableInstance.getDefault().getTable(TableKeys.TABLE);
    doneEntry = ledTable.getEntry(TableKeys.DONE);
    musicShift = ledTable.getEntry(TableKeys.MUSIC_SHIFT);
    musicShift.setInteger(MusicMode.SHIFT);
    musicSpeed = ledTable.getEntry(TableKeys.MUSIC_SPEED);
    musicSpeed.setDouble(MusicMode.SPEED);

    strips = new ArrayList<>();
    if (simulation) {
      realManager = null;
    } else {
      LEDStrip strip = LEDStrip.forSerialPort("ttyUSB0", numLeds, coloring);
      strips.add(strip);
      realManager = new LEDManager(strip);
    }

    thread =
        new LEDControllerThread(
            () -> {
              for (LEDStrip strip : strips) {
                strip.show();
              }
            });

    modes = new HashMap<>();
    createMode(0, FillMode::new);
    createMode(1, MusicMode::new);

    currentModeId = 0;
    currentMode = modes.get(currentModeId).get();
    currentMode.set(0);
  }

  /**
   * @param name The name of the LED strip (shown on the simulation window)
   * @param index The start of the LED strip in the combined strip of all LEDs
   * @param length The length of the LED strip in the combined strip of all LEDs
   * @param width The width of the simulation window
   * @param height The height of the simulation window
   * @param realPostProcessor Called to modify the {@link LEDCanvas} before returning when on the
   *     actual robot
   * @param simPostProcessor Called to modify the {@link LEDCanvas} before returning when in
   *     simulation
   */
  protected LEDCanvas createStrip(
      String name,
      int index,
      int length,
      int width,
      int height,
      UnaryOperator<LEDCanvas> realPostProcessor,
      UnaryOperator<LEDCanvas> simPostProcessor) {
    if (simulation) {
      LEDStrip strip = LEDStripSimulation.showNewSimulation(robot, name, width, height);
      strips.add(strip);
      return simPostProcessor.apply(strip);
    } else {
      return realPostProcessor.apply(realManager.newSection().takeRangeLen(index, length).build());
    }
  }

  /**
   * This assumes the length of the LED strip in the combined strip of all LEDs is {@code width *
   * height}
   *
   * @param name The name of the LED strip (shown on the simulation window)
   * @param index The start of the LED strip in the combined strip of all LEDs
   * @param width The width of the simulation window
   * @param height The height of the simulation window
   */
  protected LEDCanvas createStrip(String name, int index, int width, int height) {
    return createStrip(
        name,
        index,
        width * height,
        width,
        height,
        UnaryOperator.identity(),
        UnaryOperator.identity());
  }

  /**
   * @param name The name of the LED strip (shown on the simulation window)
   * @param index The start of the LED strip in the combined strip of all LEDs
   * @param length The length of the LED strip in the combined strip of all LEDs
   * @param vertical If the simulation window should show the strip vertically
   * @param reversed If the simulation window should show the strip right->left/down->up
   */
  protected LEDCanvas createStrip(
      String name, int index, int length, boolean vertical, boolean reversed) {
    int simLength = (reversed ? -1 : 1) * length;
    return createStrip(
        name,
        index,
        length,
        vertical ? 1 : simLength,
        vertical ? simLength : 1,
        UnaryOperator.identity(),
        UnaryOperator.identity());
  }

  protected void createMode(int id, Supplier<Mode> mode) {
    modes.put(id, mode);
  }

  private void createMode(int id, Function<LEDs, Mode> mode) {
    createMode(id, () -> mode.apply(this));
  }

  public void start() {
    thread.start();

    ledTable.getTopic(TableKeys.MODE).genericSubscribe(PubSubOption.sendAll(true));
    ledTable.addListener(
        TableKeys.MODE,
        EnumSet.of(NetworkTableEvent.Kind.kValueAll, NetworkTableEvent.Kind.kImmediate),
        (table, key, event) -> {
          long data = event.valueData.value.getInteger();
          int modeId = (int) (data >> 32);
          int modeArg = (int) (data & 0xFFFFFFFF);

          System.out.println("New Mode: " + modeId + " [" + modeArg + "]");

          if (currentModeId == modeId) {
            if (currentMode.onNewArg(modeArg)) {
              return;
            }
          }

          Supplier<Mode> mode = modes.get(modeId);
          if (mode == null) {
            done();
          } else {
            thread.clearControllers();
            currentModeId = modeId;
            currentMode = mode.get();
            currentMode.set(modeArg);
          }
        });
  }

  public void done() {
    doneEntry.setInteger(doneEntry.getInteger(0) + 1);
  }

  public long getMusicShift() {
    return musicShift.getInteger(MusicMode.SHIFT);
  }

  public double getMusicSpeed() {
    return musicSpeed.getDouble(MusicMode.SPEED);
  }

  public List<LEDStrip> getStrips() {
    return strips;
  }

  public LEDControllerThread getThread() {
    return thread;
  }
}
