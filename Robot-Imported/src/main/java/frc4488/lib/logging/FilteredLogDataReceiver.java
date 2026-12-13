package frc4488.lib.logging;

import com.google.gson.Gson;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchType;
import org.wpilib.driverstation.DriverStationErrors;
import org.wpilib.driverstation.MatchType;
import org.wpilib.system.Filesystem;
import frc4488.robot.constants.Constants;
import java.io.File;
import java.io.IOException;
import java.lang.reflect.Field;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.HashMap;
import java.util.Map;
import java.util.Set;
import java.util.function.Predicate;
import java.util.stream.Collectors;
import org.littletonrobotics.junction.LogDataReceiver;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LogTable.LogValue;
import org.littletonrobotics.junction.networktables.NT4Publisher;

public class FilteredLogDataReceiver implements LogDataReceiver {

  private static final Path NT_FILTER_PATH =
      new File(Filesystem.getDeployDirectory(), "advantageKitNTFilter.json").toPath();

  public static FilteredLogDataReceiver createNTFilter() throws IOException {
    Map<LeveledSmartDashboard, Set<String>> fileFilter = new HashMap<>();
    try {
      JsonObject filterJson =
          new Gson().fromJson(Files.readString(NT_FILTER_PATH), JsonObject.class);
      for (Map.Entry<String, JsonElement> levelJson : filterJson.entrySet()) {
        LeveledSmartDashboard level = LeveledSmartDashboard.valueOf(levelJson.getKey());
        Set<String> keys =
            levelJson.getValue().getAsJsonArray().asList().stream()
                .map(JsonElement::getAsString)
                .collect(Collectors.toUnmodifiableSet());
        fileFilter.put(level, keys);
      }
    } catch (Exception e) {
      throw new IOException("Failed to parse " + NT_FILTER_PATH.getFileName(), e);
    }

    return new FilteredLogDataReceiver(
        new NT4Publisher(),
        key -> {
          for (LeveledSmartDashboard level : LeveledSmartDashboard.values()) {
            if (level.isEnabled()) {
              continue;
            }
            Set<String> keys = fileFilter.get(level);
            if (keys == null) {
              continue;
            }
            for (String testKey : keys) {
              if (testKey.endsWith("/") ? key.startsWith(testKey) : key.equals(testKey)) {
                return false;
              }
            }
          }
          return true;
        },
        (field) -> {
          NTLevel level = field.getAnnotation(NTLevel.class);
          return level == null || level.value().isEnabled();
        });
  }

  private final LogDataReceiver receiver;
  private final Predicate<String> generalFilter;
  private final Predicate<Field> fieldFilter;

  private final Map<String, Class<?>> classCache;
  private final Map<Class<?>, Map<String, Field>> fieldCache;

  public FilteredLogDataReceiver(
      LogDataReceiver receiver, Predicate<String> generalFilter, Predicate<Field> fieldFilter) {
    this.receiver = receiver;
    this.generalFilter = generalFilter;
    this.fieldFilter = fieldFilter;

    this.classCache = new HashMap<>();
    this.fieldCache = new HashMap<>();
  }

  @Override
  public void start() {
    receiver.start();
  }

  @Override
  public void putTable(LogTable table) throws InterruptedException {
    if (MatchState.getMatchType() != MatchType.NONE && !Constants.IS_REPLAY) {
      return;
    }

    LogTable filteredTable = LogTable.clone(table);
    filteredTable
        .getAll(false)
        .keySet()
        .removeIf(
            key -> {
              if (key.endsWith("/_type") || !generalFilter.test(key)) {
                return true;
              }

              int lastTable = key.lastIndexOf('/');
              if (lastTable == -1) {
                return false;
              }
              LogValue _typeLogValue =
                  table.getAll(false).get(key.substring(0, lastTable) + "/_type");
              if (_typeLogValue == null) {
                return false;
              }
              String _type = _typeLogValue.getString(null);
              if (_type == null) {
                return false;
              }
              Class<?> clazz =
                  classCache.computeIfAbsent(
                      _type,
                      _type2 -> {
                        try {
                          return getClass().getClassLoader().loadClass(_type);
                        } catch (ClassNotFoundException e) {
                          return null;
                        }
                      });
              if (clazz == null) {
                return false;
              }

              Field field =
                  fieldCache
                      .computeIfAbsent(clazz, clazz2 -> new HashMap<>())
                      .computeIfAbsent(
                          key.substring(lastTable + 1),
                          name -> {
                            try {
                              return clazz.getField(
                                  name.substring(0, 1).toLowerCase() + name.substring(1));
                            } catch (NoSuchFieldException | SecurityException e) {
                              return null;
                            }
                          });
              if (field == null) {
                return false;
              }
              return !fieldFilter.test(field);
            });
    receiver.putTable(filteredTable);
  }
}
