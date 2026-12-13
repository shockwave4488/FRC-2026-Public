package shockwave.leds.modes;

public interface Mode {
  public void set(int arg);

  public default boolean onNewArg(int arg) {
    return false;
  }
}
