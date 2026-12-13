package frc4488.lib.dashboard.gui;

import org.wpilib.networktables.GenericPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.NetworkTableValue;
import java.io.IOException;
import org.msgpack.core.MessagePacker;

public class GraphWidget extends Widget {

  private final String name;
  private final String path;
  private GenericPublisher publisher;

  public GraphWidget(String name, String path) {
    super("graph");
    this.name = name;
    this.path = path;
  }

  public GraphWidget(String name) {
    this(name, "/SmartDashboard/" + name);
  }

  public void addValue(NetworkTableValue value) {
    if (publisher == null) {
      publisher =
          NetworkTableInstance.getDefault()
              .getTopic(path)
              .genericPublish(value.getType().getValueStr());
    }
    publisher.set(value);
  }

  @Override
  protected void sendData(MessagePacker packer) throws IOException {
    packer.packString(name);
    packer.packString(path);
  }
}
