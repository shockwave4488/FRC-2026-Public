package frc4488.robot.subsystems.leds;

import frc4488.lib.devices.Conductor;
import frc4488.lib.devices.ConductorEventListener;
import frc4488.lib.wpiextensions.PriorityManager;
import java.util.function.BiConsumer;

public class LEDConductorEventListener<T extends Enum<T>> implements ConductorEventListener {

  private final Conductor conductor;
  private final PriorityManager<T> ledController;
  private final T musicPriority;
  private final BiConsumer<T, LEDMode> modeSetter;
  private int songId;
  private long startTime;
  private int songTime;

  public LEDConductorEventListener(
      Conductor conductor,
      PriorityManager<T> ledController,
      T musicPriority,
      BiConsumer<T, LEDMode> modeSetter) {
    this.conductor = conductor;
    this.ledController = ledController;
    this.musicPriority = musicPriority;
    this.modeSetter = modeSetter;
  }

  @Override
  public void onPlay(String song) {
    songId = conductor.getSongs().indexOf(song);
    startTime = System.currentTimeMillis();
    songTime = 0;
    modeSetter.accept(musicPriority, LEDMode.music(songId, 0));
    ledController.disableState(musicPriority); // Restart the mode if it is running
    ledController.enableState(musicPriority);
  }

  @Override
  public void onPause() {
    songTime += System.currentTimeMillis() - startTime;
    ledController.disableState(musicPriority);
  }

  @Override
  public void onResume() {
    startTime = System.currentTimeMillis();
    modeSetter.accept(musicPriority, LEDMode.music(songId, songTime));
    ledController.enableState(musicPriority);
  }

  @Override
  public void onStop() {
    ledController.disableState(musicPriority);
  }
}
