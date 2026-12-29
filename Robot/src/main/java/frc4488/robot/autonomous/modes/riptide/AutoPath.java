package frc4488.robot.autonomous.modes.riptide;

import com.google.gson.Gson;
import com.google.gson.JsonArray;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import com.google.gson.JsonParseException;
import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import frc4488.lib.logging.LogFile;
import frc4488.lib.logging.LogLevel;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefPillar;
import frc4488.robot.constants.Constants2025.FieldConstants.SourcePosition;
import frc4488.robot.constants.Constants2025.FieldConstants.StartPosition;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

@SuppressFBWarnings(value = "EI_EXPOSE_REP", justification = "pillars & sources should be mutable")
public record AutoPath(
    StartPosition start,
    List<ReefPillar> pillars,
    List<Integer> levels,
    List<SourcePosition> sources) {
  private static final int FILE_VERSION = 0;

  public static Optional<AutoPath> readFromFile(File file, LogFile log) {
    try {
      JsonObject json = new Gson().fromJson(Files.readString(file.toPath()), JsonObject.class);
      if (json.get("version").getAsInt() != FILE_VERSION) {
        throw new IOException("Mismatched version");
      }

      StartPosition start = StartPosition.valueOf(json.get("start").getAsString());
      JsonArray pillarsJson = json.getAsJsonArray("pillars");
      JsonArray levelsJson = json.getAsJsonArray("levels");
      JsonArray sourcesJson = json.getAsJsonArray("sources");

      if (pillarsJson.size() != levelsJson.size()) {
        throw new IOException("Unexpected number of pillars and levels");
      }
      if (pillarsJson.size() != sourcesJson.size()
          && pillarsJson.size() != sourcesJson.size() + 1) {
        throw new IOException("Unexpected number of pillars and sources");
      }

      AutoPath autoPath = new AutoPath(start);
      for (JsonElement pillarJson : pillarsJson) {
        autoPath.pillars.add(ReefPillar.valueOf(pillarJson.getAsString()));
      }
      for (JsonElement levelJson : levelsJson) {
        autoPath.levels.add(levelJson.getAsInt());
      }
      for (JsonElement sourceJson : sourcesJson) {
        autoPath.sources.add(SourcePosition.valueOf(sourceJson.getAsString()));
      }
      return Optional.of(autoPath);
    } catch (IOException | ClassCastException | IllegalArgumentException | JsonParseException e) {
      log.println(LogLevel.ERROR, "Failed to read auto path '" + file.getName() + "'", e);
      return Optional.empty();
    }
  }

  public AutoPath(StartPosition start) {
    this(start, new ArrayList<>(), new ArrayList<>(), new ArrayList<>());
  }

  @Override
  public String toString() {
    StringBuilder output = new StringBuilder();
    output.append(start);
    for (int i = 0; i < pillars.size(); i++) {
      output.append(" -> ");
      output.append(pillars.get(i));
      if (i < sources.size()) {
        output.append(" -> ");
        output.append(sources.get(i));
      }
    }
    return output.toString();
  }
}
