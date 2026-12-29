package frc4488.lib.autonomous.choreo.constraints;

import com.google.gson.JsonObject;
import frc4488.lib.autonomous.choreo.ChoreoUtil;

public class MaxAccelerationChoreoConstraint extends ChoreoConstraint {

  public static MaxAccelerationChoreoConstraint deserialize(JsonObject json) {
    return new MaxAccelerationChoreoConstraint(json);
  }

  private final double max;

  public MaxAccelerationChoreoConstraint(int from, int to, boolean enabled, double max) {
    super(from, to, enabled);
    this.max = max;
  }

  protected MaxAccelerationChoreoConstraint(JsonObject json) {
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
        .add("max", ChoreoUtil.createNumberObject(max, "m / s ^ 2"));
    return json;
  }

  @Override
  protected String getType() {
    return "MaxAcceleration";
  }
}
