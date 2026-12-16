package frc4488.lib.dashboard.gui;

import java.io.IOException;
import org.msgpack.core.MessagePacker;

public class DisplayWidget extends Widget {

  public enum Size {
    /** Large text (similar to a header) */
    DEFAULT,
    /** Normal sized text (1em) */
    SMALL
  }

  private final String value;
  private final Size size;

  /**
   * Display a string
   *
   * @param value The value to display, using {key} to reference a network table entry
   * @param size The size of the text
   */
  public DisplayWidget(String value, Size size) {
    super("display");
    this.value = value;
    this.size = size;
  }

  /**
   * Display a string
   *
   * @param value The value to display, using {key} to reference a network table entry
   */
  public DisplayWidget(String value) {
    this(value, Size.DEFAULT);
  }

  @Override
  protected void sendData(MessagePacker packer) throws IOException {
    packer.packString(value);
    packer.packByte((byte) size.ordinal());
  }
}
