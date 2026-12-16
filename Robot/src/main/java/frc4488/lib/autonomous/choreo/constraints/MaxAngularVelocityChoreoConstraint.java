package frc4488.lib.autonomous.choreo.constraints;

import com.google.gson.JsonObject;
import frc4488.lib.autonomous.choreo.ChoreoUtil;

public class MaxAngularVelocityChoreoConstraint extends ChoreoConstraint {

  public static MaxAngularVelocityChoreoConstraint deserialize(JsonObject json) {
    return new MaxAngularVelocityChoreoConstraint(json);
  }

  private final double max;

  /**
   * @param from
   * @param to
   * @param enabled
   * @param max In radians per second
   */
  public MaxAngularVelocityChoreoConstraint(int from, int to, boolean enabled, double max) {
    super(from, to, enabled);
    this.max = max;
  }

  protected MaxAngularVelocityChoreoConstraint(JsonObject json) {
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
        .add("max", ChoreoUtil.createNumberObject(max, "rad / s"));
    return json;
  }

  @Override
  protected String getType() {
    return "MaxAngularVelocity";
  }
}
