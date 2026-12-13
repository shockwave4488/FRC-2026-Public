package frc4488.lib.dashboard.gui;

import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc4488.robot.constants.Constants2022;
import frc4488.robot.constants.Constants2023;
import frc4488.robot.constants.Constants2024;
import frc4488.robot.constants.Constants2025;
import frc4488.robot.constants.Constants2026;
import java.io.IOException;
import java.util.HashMap;
import java.util.Map;
import org.msgpack.core.MessagePacker;
import org.msgpack.core.MessageUnpacker;

public class FieldWidget extends Widget {

  public enum FieldYear {
    Y2026(
        2026, Constants2026.FieldConstants.FIELD_LENGTH, Constants2026.FieldConstants.FIELD_WIDTH),
    Y2025(
        2025, Constants2025.FieldConstants.FIELD_LENGTH, Constants2025.FieldConstants.FIELD_WIDTH),
    Y2024(
        2024, Constants2024.FieldConstants.FIELD_LENGTH, Constants2024.FieldConstants.FIELD_WIDTH),
    Y2023(
        2023, Constants2023.FieldConstants.FIELD_LENGTH, Constants2023.FieldConstants.FIELD_WIDTH),
    /** Positions on the field seem to slightly disagree with Shuffleboard */
    Y2022(
        2022,
        Constants2022.FieldConstants.HUB_CENTER.getX() * 2,
        Constants2022.FieldConstants.HUB_CENTER.getY() * 2);

    private final short year;
    private final double width;
    private final double height;

    private FieldYear(int year, double width, double height) {
      this.year = (short) year;
      this.width = width;
      this.height = height;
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
   * @param name The name of the {@link SmartDashboard} entry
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
