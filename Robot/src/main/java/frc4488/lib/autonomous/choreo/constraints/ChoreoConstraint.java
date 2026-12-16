package frc4488.lib.autonomous.choreo.constraints;

import com.google.gson.JsonObject;
import com.google.gson.JsonPrimitive;

public abstract class ChoreoConstraint {

  public static ChoreoConstraint deserialize(JsonObject json) {
    String type = json.getAsJsonObject("data").get("type").getAsString();
    return switch (type) {
      case "StopPoint" -> StopPointChoreoConstraint.deserialize(json);
      case "MaxVelocity" -> MaxVelocityChoreoConstraint.deserialize(json);
      case "MaxAcceleration" -> MaxAccelerationChoreoConstraint.deserialize(json);
      case "MaxAngularVelocity" -> MaxAngularVelocityChoreoConstraint.deserialize(json);
      case "PointAt" -> PointAtChoreoConstraint.deserialize(json);
      case "KeepInCircle" -> KeepInCircleChoreoConstraint.deserialize(json);
      case "KeepInRectangle" -> KeepInRectangleChoreoConstraint.deserialize(json);
      case "KeepInLane" -> KeepInLaneChoreoConstraint.deserialize(json);
      case "KeepOutCircle" -> KeepOutCircleChoreoConstraint.deserialize(json);
      default -> throw new IllegalArgumentException("Unknown constraint type '" + type + "'");
    };
  }

  protected static int deserializeBound(JsonPrimitive waypoint) {
    if (waypoint.isString()) {
      switch (waypoint.getAsString()) {
        case "first":
          return Integer.MIN_VALUE;
        case "last":
          return Integer.MAX_VALUE;
      }
    }
    return waypoint.getAsInt();
  }

  protected static JsonPrimitive serializeBound(int waypoint) {
    if (waypoint == Integer.MIN_VALUE) {
      return new JsonPrimitive("first");
    }
    if (waypoint == Integer.MAX_VALUE) {
      return new JsonPrimitive("last");
    }
    return new JsonPrimitive(waypoint);
  }

  /** {@link Integer#MIN_VALUE} and {@link Integer#MAX_VALUE} used to indicate first and last */
  private final int from;

  /** {@link Integer#MIN_VALUE} and {@link Integer#MAX_VALUE} used to indicate first and last */
  private final int to;

  private final boolean enabled;

  public ChoreoConstraint(int from, int to, boolean enabled) {
    this.from = from;
    this.to = to;
    this.enabled = enabled;
  }

  protected ChoreoConstraint(JsonObject json) {
    this(
        deserializeBound(json.getAsJsonPrimitive("from")),
        deserializeBound(json.getAsJsonPrimitive("to")),
        json.get("enabled").getAsBoolean());
  }

  public int getFrom() {
    return from;
  }

  public int getTo() {
    return to;
  }

  public boolean isEnabled() {
    return enabled;
  }

  public JsonObject serialize() {
    JsonObject json = new JsonObject();

    json.add("from", serializeBound(from));
    json.add("to", serializeBound(to));
    json.addProperty("enabled", enabled);

    JsonObject data = new JsonObject();
    json.add("data", data);
    data.addProperty("type", getType());
    data.add("props", new JsonObject());

    return json;
  }

  protected abstract String getType();
}
