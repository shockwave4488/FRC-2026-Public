package frc4488.lib.autonomous.choreo.constraints;

import com.google.gson.JsonObject;
import frc4488.lib.autonomous.choreo.ChoreoUtil;

public class MaxVelocityChoreoConstraint extends ChoreoConstraint {

  public static MaxVelocityChoreoConstraint deserialize(JsonObject json) {
    return new MaxVelocityChoreoConstraint(json);
  }

  private final double max;

  public MaxVelocityChoreoConstraint(int from, int to, boolean enabled, double max) {
    super(from, to, enabled);
    this.max = max;
  }

  protected MaxVelocityChoreoConstraint(JsonObject json) {
    super(json);
    this.max =
        ChoreoUtil.getNumberFromObject(
            json.getAsJsonObject("data").getAsJsonObject("props").get("max"));
  }

  public double getMax() {
    return max;
  }

  @Override
  public JsonObject serialize() {
    JsonObject json = super.serialize();
    json.getAsJsonObject("data")
        .getAsJsonObject("props")
        .add("max", ChoreoUtil.createNumberObject(max, "m / s"));
    return json;
  }

  @Override
  protected String getType() {
    return "MaxVelocity";
  }
}
