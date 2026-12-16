package frc4488.lib.autonomous.choreo.constraints;

import com.google.gson.JsonObject;
import frc4488.lib.autonomous.choreo.ChoreoUtil;

public class KeepInLaneChoreoConstraint extends ChoreoConstraint {

  public static KeepInLaneChoreoConstraint deserialize(JsonObject json) {
    return new KeepInLaneChoreoConstraint(json);
  }

  private final double tolerance;

  public KeepInLaneChoreoConstraint(int from, int to, boolean enabled, double tolerance) {
    super(from, to, enabled);
    this.tolerance = tolerance;
  }

  protected KeepInLaneChoreoConstraint(JsonObject json) {
    super(json);
    this.tolerance =
        ChoreoUtil.getNumberFromObject(
            json.getAsJsonObject("data").getAsJsonObject("props").get("tolerance"));
  }

  public double getTolerance() {
    return tolerance;
  }

  @Override
  public JsonObject serialize() {
    JsonObject json = super.serialize();
    json.getAsJsonObject("data")
        .getAsJsonObject("props")
        .add("tolerance", ChoreoUtil.createNumberObject(tolerance, "m"));
    return json;
  }

  @Override
  protected String getType() {
    return "KeepInLane";
  }
}
