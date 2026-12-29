package frc4488.lib.dashboard.gui;

import edu.wpi.first.networktables.GenericSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.NetworkTableType;
import frc4488.lib.dashboard.DashboardServer;
import java.io.IOException;
import org.msgpack.core.MessagePacker;

public class TextFieldWidget extends Widget {

  private final String name;
  private final String placeholder;
  private String initialValue;
  private final DashboardServer dashboard;
  private final GenericSubscriber value;
  private boolean initialValueSent;

  /**
   * @param name A label to appear before the text field (can be null)
   * @param placeholder Text that should show inside the text field when empty (can be null)
   * @param value What the text field should be initialized to (can be null)
   * @param dashboard
   */
  public TextFieldWidget(String name, String placeholder, String value, DashboardServer dashboard) {
    super("text_field");
    this.name = name;
    this.placeholder = placeholder;
    this.initialValue = value;
    this.dashboard = dashboard;
    this.value =
        NetworkTableInstance.getDefault()
            .getTopic("/Dashboard/text_field_" + getId() + "/value")
            .genericSubscribe(NetworkTableType.kString.getValueStr());
  }

  public void setValue(String value) {
    initialValue = value;
    initialValueSent = false;
    sendPacket(packer -> packer.packString(value), dashboard);
  }

  public String getValue() {
    return value.getString(initialValue == null ? "" : initialValue);
  }

  @Override
  protected void sendData(MessagePacker packer) throws IOException {
    packer.packBoolean(name != null);
    if (name != null) {
      packer.packString(name);
    }

    packer.packBoolean(placeholder != null);
    if (placeholder != null) {
      packer.packString(placeholder);
    }

    packer.packString(initialValueSent || initialValue == null ? getValue() : initialValue);
    initialValueSent = true;
  }
}
