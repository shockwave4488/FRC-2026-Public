package frc4488.lib.autonomous.choreo.constraints;

import com.google.gson.JsonNull;
import com.google.gson.JsonObject;

public class StopPointChoreoConstraint extends ChoreoConstraint {

  public static StopPointChoreoConstraint deserialize(JsonObject json) {
    return new StopPointChoreoConstraint(json);
  }

  public StopPointChoreoConstraint(int waypoint, boolean enabled) {
    super(waypoint, waypoint, enabled);
  }

  protected StopPointChoreoConstraint(JsonObject json) {
    this(deserializeBound(json.getAsJsonPrimitive("from")), json.get("enabled").getAsBoolean());
  }

  @Override
  public JsonObject serialize() {
    JsonObject json = super.serialize();
    json.add("to", JsonNull.INSTANCE);
    return json;
  }

  @Override
  protected String getType() {
    return "StopPoint";
  }
}
