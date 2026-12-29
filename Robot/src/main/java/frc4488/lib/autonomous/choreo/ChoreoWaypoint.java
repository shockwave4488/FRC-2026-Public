package frc4488.lib.autonomous.choreo;

import com.google.gson.JsonObject;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;

public record ChoreoWaypoint(
    double x,
    double y,
    Rotation2d heading,
    /**
     * The number of samples in between this and the next waypoint (usually determined by the time
     * step)
     */
    int intervals,
    /**
     * If this waypoint delineates the start of a new section that should be distinguishable in code
     */
    boolean split,
    /** If the waypoint should affect the path (fixHeading must be false if this is false) */
    boolean fixTranslation,
    /** If the waypoint should affect the rotation (must be false if fixTranslation is false) */
    boolean fixHeading,
    /** If the intervals field should override the default from the time step */
    boolean overrideIntervals) {
  public static ChoreoWaypoint deserialize(JsonObject json) {
    return new ChoreoWaypoint(
        ChoreoUtil.getNumberFromObject(json.get("x")),
        ChoreoUtil.getNumberFromObject(json.get("y")),
        Rotation2d.fromRadians(ChoreoUtil.getNumberFromObject(json.get("heading"))),
        json.get("intervals").getAsInt(),
        json.get("split").getAsBoolean(),
        json.get("fixTranslation").getAsBoolean(),
        json.get("fixHeading").getAsBoolean(),
        json.get("overrideIntervals").getAsBoolean());
  }

  public ChoreoWaypoint(
      Pose2d pose,
      int intervals,
      boolean split,
      boolean fixTranslation,
      boolean fixHeading,
      boolean overrideIntervals) {
    this(
        pose.getX(),
        pose.getY(),
        pose.getRotation(),
        intervals,
        split,
        fixTranslation,
        fixHeading,
        overrideIntervals);
  }

  public ChoreoWaypoint(Pose2d pose) {
    this(pose, 0, false, true, true, false);
  }

  public JsonObject serialize() {
    JsonObject json = new JsonObject();
    json.add("x", ChoreoUtil.createNumberObject(x, "m"));
    json.add("y", ChoreoUtil.createNumberObject(y, "m"));
    json.add("heading", ChoreoUtil.createNumberObject(heading.getRadians(), "rad"));
    json.addProperty("intervals", intervals);
    json.addProperty("split", split);
    json.addProperty("fixTranslation", fixTranslation);
    json.addProperty("fixHeading", fixHeading);
    json.addProperty("overrideIntervals", overrideIntervals);
    return json;
  }
}
