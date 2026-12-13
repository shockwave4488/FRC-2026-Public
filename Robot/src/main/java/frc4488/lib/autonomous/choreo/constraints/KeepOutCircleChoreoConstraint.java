package frc4488.lib.autonomous.choreo.constraints;

import com.google.gson.JsonObject;
import frc4488.lib.autonomous.choreo.ChoreoUtil;

public class KeepOutCircleChoreoConstraint extends ChoreoConstraint {

  public static KeepOutCircleChoreoConstraint deserialize(JsonObject json) {
    return new KeepOutCircleChoreoConstraint(json);
  }

  private final double x;
  private final double y;
  private final double radius;

  public KeepOutCircleChoreoConstraint(
      int from, int to, boolean enabled, double x, double y, double radius) {
    super(from, to, enabled);
    this.x = x;
    this.y = y;
    this.radius = radius;
  }

  protected KeepOutCircleChoreoConstraint(JsonObject json) {
    super(json);
    JsonObject props = json.getAsJsonObject("data").getAsJsonObject("props");
    this.x = ChoreoUtil.getNumberFromObject(props.get("x"));
    this.y = ChoreoUtil.getNumberFromObject(props.get("y"));
    this.radius = ChoreoUtil.getNumberFromObject(props.get("r"));
  }

  public double getX() {
    return x;
  }

  public double getY() {
    return y;
  }

  public double getRadius() {
    return radius;
  }

  @Override
  public JsonObject serialize() {
    JsonObject json = super.serialize();
    JsonObject props = json.getAsJsonObject("data").getAsJsonObject("props");
    props.add("x", ChoreoUtil.createNumberObject(x, "m"));
    props.add("y", ChoreoUtil.createNumberObject(y, "m"));
    props.add("r", ChoreoUtil.createNumberObject(radius, "m"));
    return json;
  }

  @Override
  protected String getType() {
    return "KeepOutCircle";
  }
}
