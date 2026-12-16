package frc4488.lib.autonomous.choreo;

import com.google.gson.Gson;
import com.google.gson.JsonArray;
import com.google.gson.JsonObject;
import frc4488.lib.autonomous.choreo.constraints.ChoreoConstraint;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.List;

public class ChoreoTrajectory {

  private static final int VERSION = 1;

  private final Path file;
  private final JsonObject json;
  private final JsonObject params;

  public ChoreoTrajectory(String name, Path file, JsonObject json) {
    if (json.get("version").getAsInt() != VERSION) {
      throw new IllegalArgumentException("Unsupported trajectory version!");
    }

    this.file = file;
    this.json = json;

    json.addProperty("name", name);
    params = json.getAsJsonObject("params");
  }

  JsonObject getJson() {
    return json;
  }

  /**
   * @param seconds The amount of time between each sample along the path (default is 0.05 s)
   */
  public void setTimeStep(double seconds) {
    params.add("targetDt", ChoreoUtil.createNumberObject(seconds, "s"));
  }

  /**
   * @return The amount of time between each sample along the path
   */
  public double getTimeStep() {
    return ChoreoUtil.getNumberFromObject(params.get("targetDt"));
  }

  public void setWaypoints(List<ChoreoWaypoint> waypoints) {
    JsonArray waypointsJson = new JsonArray();
    waypoints.forEach(waypoint -> waypointsJson.add(waypoint.serialize()));
    params.add("waypoints", waypointsJson);
  }

  public List<ChoreoWaypoint> getWaypoints() {
    List<ChoreoWaypoint> waypoints = new ArrayList<>();
    params
        .getAsJsonArray("waypoints")
        .forEach(waypoint -> waypoints.add(ChoreoWaypoint.deserialize(waypoint.getAsJsonObject())));
    return waypoints;
  }

  public void setConstraints(List<ChoreoConstraint> constraints) {
    JsonArray constraintsJson = new JsonArray();
    constraints.forEach(constraint -> constraintsJson.add(constraint.serialize()));
    params.add("constraints", constraintsJson);
  }

  public List<ChoreoConstraint> getConstraints() {
    List<ChoreoConstraint> constraints = new ArrayList<>();
    params
        .getAsJsonArray("constraints")
        .forEach(
            constraint ->
                constraints.add(ChoreoConstraint.deserialize(constraint.getAsJsonObject())));
    return constraints;
  }

  public boolean isGenerated() {
    return !json.getAsJsonObject("trajectory").getAsJsonArray("splits").isEmpty();
  }

  public double getGeneratedTime() {
    if (!isGenerated()) {
      throw new IllegalArgumentException("Trajectory isn't generated!");
    }
    JsonArray samples = json.getAsJsonObject("trajectory").getAsJsonArray("samples");
    return samples.get(samples.size() - 1).getAsJsonObject().get("t").getAsDouble();
  }

  public void save() throws IOException {
    Files.writeString(file, new Gson().toJson(json));
  }
}
