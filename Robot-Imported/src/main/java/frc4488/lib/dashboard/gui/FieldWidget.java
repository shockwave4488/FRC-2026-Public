package frc4488.lib.dashboard.gui;

import org.wpilib.fields.Field;
import org.wpilib.fields.Fields;
import org.wpilib.math.geometry.Translation2d;
import org.wpilib.smartdashboard.Field2d;
import java.io.IOException;
import java.util.HashMap;
import java.util.Map;
import org.msgpack.core.MessagePacker;
import org.msgpack.core.MessageUnpacker;

public class FieldWidget extends Widget {

  public enum FieldYear {
    Y2027(2027, 1, 1),
    Y2026(2026, 16.54, 8.07);

    public final short year;
    public final double width;
    public final double height;

    private FieldYear(int year, double width, double height) {
      this.year = (short) year;
      this.width = width;
      this.height = height;
    }

    public static Field getField(FieldYear year) {
      return switch (year) {
        case Y2026 -> Field.loadField(Fields.FRC_2026_REBUILT_WELDED);
        default -> null;
      };
    }
  }

  private static record Button(Translation2d pos, boolean showName, Runnable onClick) {}

  private final String name;
  private final FieldYear year;
  private final Map<String, Button> buttons;

  /**
   * Use {@link Field2d} and send it separately with the same name To render a trajectory, use
   * "[Trajectory] ObjectName" instead of "ObjectName" Note: This widget uses the faster
   * NetworkTables update period specified in index.html
   *
   * @param name The name of the {@link Telemetry} entry
   */
  public FieldWidget(String name, FieldYear year) {
    super("field");
    this.name = name;
    this.year = year;
    this.buttons = new HashMap<>();
  }

  public FieldWidget addButton(String name, Translation2d pos, boolean showName, Runnable onClick) {
    buttons.put(name, new Button(pos, showName, onClick));
    return this;
  }

  @Override
  protected void sendData(MessagePacker packer) throws IOException {
    packer.packString(name);
    packer.packShort(year.year);
    packer.packDouble(year.width);
    packer.packDouble(year.height);
    packer.packInt(buttons.size());
    for (Map.Entry<String, Button> button : buttons.entrySet()) {
      packer.packString(button.getKey());
      packer.packDouble(button.getValue().pos().getX());
      packer.packDouble(button.getValue().pos().getY());
      packer.packBoolean(button.getValue().showName());
    }
  }

  @Override
  public void handlePacket(MessageUnpacker msg) throws IOException {
    Button button = buttons.get(msg.unpackString());
    if (button != null) {
      button.onClick().run();
    }
  }
}
