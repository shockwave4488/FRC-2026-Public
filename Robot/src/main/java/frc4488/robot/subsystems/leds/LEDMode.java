package frc4488.robot.subsystems.leds;

public record LEDMode(int id, int arg) {
  public static LEDMode fill(int color) {
    return new LEDMode(0, color);
  }

  public static LEDMode blank() {
    return fill(0x000000);
  }

  /**
   * Only supported by {@link RaspberryPiLEDController}
   *
   * @param songId Must be in the range 0-255
   * @param skipMillis Some of the data will be discarded, so songs more than 4.6 hours long cannot
   *     be accurately resumed
   */
  public static LEDMode music(int songId, int skipMillis) {
    if (songId < 0 || songId > 255) {
      throw new IllegalArgumentException("The song id must be between 0 and 255");
    }
    if (skipMillis > 0xFF_FFFF) {
      throw new IllegalArgumentException("The skip millis must be <= 0xFFFFFF");
    }
    // Top byte is the song id, the rest are the time
    return new LEDMode(1, (songId << 24) | (skipMillis & 0xFF_FFFF));
  }

  public LEDMode(int id) {
    this(id, 0);
  }
}
