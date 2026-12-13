package frc4488.lib.dashboard.gui;

import org.wpilib.networktables.GenericPublisher;
import org.wpilib.networktables.NetworkTableInstance;
import org.wpilib.networktables.NetworkTableType;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.command2.InstantCommand;
import java.io.IOException;
import org.msgpack.core.MessagePacker;
import org.msgpack.core.MessageUnpacker;

public class ButtonWidget extends Widget {

  private final String name;
  private final Runnable onClick;
  private final GenericPublisher clickIdPub;
  private int clickId;

  public ButtonWidget(String name, Runnable onClick) {
    super("button");
    this.name = name;
    this.onClick = onClick;
    this.clickIdPub =
        NetworkTableInstance.getDefault()
            .getTopic("/Dashboard/button_" + getId() + "/clickId")
            .genericPublish(NetworkTableType.INTEGER.getValueStr());
    this.clickIdPub.setInteger(clickId);
    Telemetry.log(
        name, new InstantCommand(this::click).ignoringDisable(true).withName(name));
  }

  public void click() {
    // This notifies the dashboard that the click was received
    clickIdPub.setInteger(++clickId);
    onClick.run();
  }

  @Override
  protected void sendData(MessagePacker packer) throws IOException {
    packer.packString(name);
  }

  @Override
  public void handlePacket(MessageUnpacker msg) {
    click();
  }
}
