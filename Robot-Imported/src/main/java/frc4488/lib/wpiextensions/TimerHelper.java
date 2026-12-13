package frc4488.lib.wpiextensions;

import org.wpilib.system.Timer;

public class TimerHelper extends Timer {
  public TimerHelper() {
    reset();
  }

  public static int getMatchTimeMillis() {
    return (int) (getTimestamp() * 1000);
  }
}
