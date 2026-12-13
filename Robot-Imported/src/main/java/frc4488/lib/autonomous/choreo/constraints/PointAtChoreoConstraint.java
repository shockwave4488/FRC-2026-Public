package frc4488.lib.autonomous.choreo.constraints;

import com.google.gson.JsonObject;
import frc4488.lib.autonomous.choreo.ChoreoUtil;

public class PointAtChoreoConstraint extends ChoreoConstraint {

  public static PointAtChoreoConstraint deserialize(JsonObject json) {
    return new PointAtChoreoConstraint(json);
  }

  private final double x;
  private final double y;
  private final double tolerance;
  private final boolean flip;

  public PointAtChoreoConstraint(
      int from, int to, boolean enabled, double x, double y, double tolerance, boolean flip) {
    super(from, to, enabled);
    this.x = x;
    this.y = y;
    this.tolerance = tolerance;
    this.flip = flip;
  }

  protected PointAtChoreoConstraint(JsonObject json) {
    super(json);
    JsonObject props = json.getAsJsonObject("data").getAsJsonObject("props");
    this.x = ChoreoUtil.getNumberFromObject(props.get("x"));
    this.y = ChoreoUtil.getNumberFromObject(props.get("y"));
    this.tolerance = ChoreoUtil.getNumberFromObject(props.get("tolerance"));
    this.flip = props.get("flip").getAsBoolean();
  }

  public double getX() {
    return x;
  }

  public double getY() {
    return y;
  }

  public double getTolerance() {
    return tolerance;
  }

  public boolean isFlip() {
    return flip;
  }

  @Override
  public JsonObject serialize() {
    JsonObject json = super.serialize();
    JsonObject props = json.getAsJsonObject("data").getAsJsonObject("props");
    props.add("x", ChoreoUtil.createNumberObject(x, "m"));
    props.add("y", ChoreoUtil.createNumberObject(y, "m"));
    props.add("tolerance", ChoreoUtil.createNumberObject(tolerance, "m"));
    props.addProperty("flip", flip);
    return json;
  }

  @Override
  protected String getType() {
    return "PointAt";
  }
}
