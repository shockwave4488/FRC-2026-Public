package frc4488.lib.autonomous.choreo.constraints;

import com.google.gson.JsonObject;
import frc4488.lib.autonomous.choreo.ChoreoUtil;

public class KeepInRectangleChoreoConstraint extends ChoreoConstraint {

  public static KeepInRectangleChoreoConstraint deserialize(JsonObject json) {
    return new KeepInRectangleChoreoConstraint(json);
  }

  private final double x;
  private final double y;
  private final double width;
  private final double height;

  public KeepInRectangleChoreoConstraint(
      int from, int to, boolean enabled, double x, double y, double width, double height) {
    super(from, to, enabled);
    this.x = x;
    this.y = y;
    this.width = width;
    this.height = height;
  }

  protected KeepInRectangleChoreoConstraint(JsonObject json) {
    super(json);
    JsonObject props = json.getAsJsonObject("data").getAsJsonObject("props");
    this.x = ChoreoUtil.getNumberFromObject(props.get("x"));
    this.y = ChoreoUtil.getNumberFromObject(props.get("y"));
    this.width = ChoreoUtil.getNumberFromObject(props.get("w"));
    this.height = ChoreoUtil.getNumberFromObject(props.get("h"));
  }

  public double getX() {
    return x;
  }

  public double getY() {
    return y;
  }

  public double getWidth() {
    return width;
  }

  public double getHeight() {
    return height;
  }

  @Override
  public JsonObject serialize() {
    JsonObject json = super.serialize();
    JsonObject props = json.getAsJsonObject("data").getAsJsonObject("props");
    props.add("x", ChoreoUtil.createNumberObject(x, "m"));
    props.add("y", ChoreoUtil.createNumberObject(y, "m"));
    props.add("w", ChoreoUtil.createNumberObject(width, "m"));
    props.add("h", ChoreoUtil.createNumberObject(height, "m"));
    return json;
  }

  @Override
  protected String getType() {
    return "KeepInRectangle";
  }
}
