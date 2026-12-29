package frc4488.lib.autonomous;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.commands.PathPlannerAuto;
import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import edu.wpi.first.wpilibj.DriverStation;
import frc4488.robot.constants.Constants2025;
import java.io.File;
import java.io.FileReader;
import java.io.IOException;
import java.nio.charset.Charset;
import java.nio.file.Files;
import java.nio.file.Paths;
import java.nio.file.StandardCopyOption;

public class PathPlannerUtil {
  public static class FlipPathsTask {
    private static final Gson gson = new GsonBuilder().setPrettyPrinting().create();

    @SuppressFBWarnings(
        value = "NP_NULL_ON_SOME_PATH_FROM_RETURN_VALUE",
        justification = "pathplanner/paths and pathplanner/autos are folders")
    public static void main(String[] args) throws Exception {
      File pathplannerFolder = new File("src/main/pathplanner");
      File deployPathplannerFolder = new File("src/main/deploy/pathplanner");

      File deployPathsFolder = new File(deployPathplannerFolder, "paths");
      Files.createDirectories(deployPathsFolder.toPath());
      for (File path : new File(pathplannerFolder, "paths").listFiles()) {
        try {
          flipPath(
              path,
              new File(deployPathsFolder, "Blue-" + path.getName()),
              new File(deployPathsFolder, "Red-" + path.getName()));
        } catch (Exception e) {
          throw new Exception("Failed to flip path '" + path.getName() + "'", e);
        }
      }

      File deployAutosFolder = new File(deployPathplannerFolder, "autos");
      Files.createDirectories(deployAutosFolder.toPath());
      for (File auto : new File(pathplannerFolder, "autos").listFiles()) {
        try {
          flipAuto(
              auto,
              new File(deployAutosFolder, "Blue-" + auto.getName()),
              new File(deployAutosFolder, "Red-" + auto.getName()));
        } catch (Exception e) {
          throw new Exception("Failed to flip auto '" + auto.getName() + "'", e);
        }
      }

      File navgrid = new File(pathplannerFolder, "navgrid.json");
      File deployNavgrid = new File(deployPathplannerFolder, "navgrid.json");
      if (navgrid.exists()) {
        Files.copy(navgrid.toPath(), deployNavgrid.toPath(), StandardCopyOption.REPLACE_EXISTING);
      } else {
        Files.deleteIfExists(deployNavgrid.toPath());
      }

      File noFlipFolder = new File(pathplannerFolder, "noflip");
      for (File path : noFlipFolder.listFiles()) {
        Files.copy(
            path.toPath(),
            Paths.get(deployPathsFolder.getPath() + "/" + path.getName()),
            StandardCopyOption.REPLACE_EXISTING);
      }

      File noFlipAutosFolder = new File(pathplannerFolder, "noflipautos");
      for (File auto : noFlipAutosFolder.listFiles()) {
        Files.copy(
            auto.toPath(),
            Paths.get(deployAutosFolder.getPath() + "/" + auto.getName()),
            StandardCopyOption.REPLACE_EXISTING);
      }
    }

    private static void flipPath(File source, File normalTarget, File flippedTarget)
        throws Exception {
      JsonObject normalJson = readFile(source);
      JsonObject flippedJson = normalJson.deepCopy();

      for (JsonElement waypointElement : flippedJson.get("waypoints").getAsJsonArray()) {
        JsonObject waypoint = waypointElement.getAsJsonObject();
        flipPos(waypoint.get("anchor"));

        JsonElement prevControl = waypoint.get("prevControl");
        if (!prevControl.isJsonNull()) {
          flipPos(prevControl);
        }

        JsonElement nextControl = waypoint.get("nextControl");
        if (!nextControl.isJsonNull()) {
          flipPos(nextControl);
        }
      }

      for (JsonElement rotationElement : flippedJson.get("rotationTargets").getAsJsonArray()) {
        JsonObject rotation = rotationElement.getAsJsonObject();
        rotation.addProperty(
            "rotationDegrees", flipRotation(rotation.get("rotationDegrees").getAsDouble()));
      }

      for (JsonElement pointTowardsZoneElement :
          flippedJson.get("pointTowardsZones").getAsJsonArray()) {
        flipPos(pointTowardsZoneElement.getAsJsonObject().get("fieldPosition"));
      }

      JsonArray normalEventMarkers = normalJson.get("eventMarkers").getAsJsonArray();
      JsonArray flippedEventMarkers = flippedJson.get("eventMarkers").getAsJsonArray();
      for (int i = 0; i < normalEventMarkers.size(); i++) {
        flipCommand(
            normalEventMarkers.get(i).getAsJsonObject().get("command").getAsJsonObject(),
            flippedEventMarkers.get(i).getAsJsonObject().get("command").getAsJsonObject());
      }

      JsonObject goalEndState = flippedJson.get("goalEndState").getAsJsonObject();
      goalEndState.addProperty(
          "rotation", flipRotation(goalEndState.get("rotation").getAsDouble()));

      JsonElement idealStartingStateElement = flippedJson.get("idealStartingState");
      if (!idealStartingStateElement.isJsonNull()) {
        JsonObject idealStartingState = idealStartingStateElement.getAsJsonObject();
        idealStartingState.addProperty(
            "rotation", flipRotation(idealStartingState.get("rotation").getAsDouble()));
      }

      Files.writeString(normalTarget.toPath(), gson.toJson(normalJson));
      Files.writeString(flippedTarget.toPath(), gson.toJson(flippedJson));
    }

    private static void flipAuto(File source, File normalTarget, File flippedTarget)
        throws Exception {
      JsonObject normalJson = readFile(source);
      JsonObject flippedJson = normalJson.deepCopy();

      flipCommand(
          normalJson.get("command").getAsJsonObject(),
          flippedJson.get("command").getAsJsonObject());

      Files.writeString(normalTarget.toPath(), gson.toJson(normalJson));
      Files.writeString(flippedTarget.toPath(), gson.toJson(flippedJson));
    }

    private static void flipCommand(JsonObject normalJson, JsonObject flippedJson)
        throws Exception {
      String type = normalJson.get("type").getAsString();
      JsonObject normalData = normalJson.get("data").getAsJsonObject();
      JsonObject flippedData = flippedJson.get("data").getAsJsonObject();

      switch (type) {
        case "wait", "named" -> {}
        case "path" -> {
          String pathName = normalData.get("pathName").getAsString();
          normalData.addProperty("pathName", "Blue-" + pathName);
          flippedData.addProperty("pathName", "Red-" + pathName);
        }
        case "sequential", "parallel", "race", "deadline" -> {
          JsonArray normalCommands = normalData.get("commands").getAsJsonArray();
          JsonArray flippedCommands = flippedData.get("commands").getAsJsonArray();
          for (int i = 0; i < normalCommands.size(); i++) {
            flipCommand(
                normalCommands.get(i).getAsJsonObject(), flippedCommands.get(i).getAsJsonObject());
          }
        }
        default -> {
          throw new IOException("Invalid command type '" + type + "'");
        }
      }
    }

    private static JsonObject readFile(File file) throws Exception {
      try (FileReader reader = new FileReader(file, Charset.defaultCharset())) {
        JsonObject json = gson.fromJson(reader, JsonObject.class);
        if (json.has("version") && json.get("version").getAsString().equals("2025.0")) {
          return json;
        }
        throw new IOException("Unsupported path/auto version!");
      }
    }

    private static void flipPos(JsonElement pos) {
      JsonObject obj = pos.getAsJsonObject();
      obj.addProperty("y", Constants2025.FieldConstants.FIELD_WIDTH - obj.get("y").getAsDouble());
    }

    private static double flipRotation(double rotation) {
      return -rotation;
    }
  }

  public static PathPlannerAuto buildAutoWithAlliance(String autoName) {
    return (PathPlannerAuto)
        AutoBuilder.buildAuto(DriverStation.getAlliance().orElseThrow() + "-" + autoName);
  }
}
