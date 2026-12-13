package frc4488.lib.logging;

import edu.wpi.first.math.geometry.Rotation3d;
import java.util.concurrent.atomic.AtomicReference;
import org.littletonrobotics.junction.LogTable;
import org.littletonrobotics.junction.LogTable.LogValue;
import org.littletonrobotics.junction.Logger;
import org.littletonrobotics.junction.inputs.LoggableInputs;

public class LoggingUtil {

  public static String formatRotation(Rotation3d rot) {
    return "(" + rot.getX() + ", " + rot.getY() + ", " + rot.getZ() + ")";
  }

  private interface LogTablePut<T> {
    public void put(LogTable table, String key, T value);
  }

  private interface LogTableGet<T> {
    public T get(LogTable table, String key, T defaultValue);
  }

  private static <T> T record(String key, T value, LogTablePut<T> put, LogTableGet<T> get) {
    AtomicReference<T> valueRef = new AtomicReference<>(value);
    Logger.processInputs(
        key,
        new LoggableInputs() {
          @Override
          public void toLog(LogTable table) {
            put.put(table, "value", valueRef.getPlain());
          }

          @Override
          public void fromLog(LogTable table) {
            valueRef.setPlain(get.get(table, "value", valueRef.getPlain()));
          }
        });
    return valueRef.getPlain();
  }

  public static boolean record(String key, boolean value) {
    return record(key, value, LogTable::put, LogTable::get);
  }

  public static int record(String key, int value) {
    return record(key, value, LogTable::put, LogTable::get);
  }

  public static double record(String key, double value) {
    return record(key, value, LogTable::put, LogTable::get);
  }

  public static String record(String key, String value) {
    return record(key, value, LogTable::put, LogTable::get);
  }

  public static LogValue record(String key, LogValue value) {
    return record(
        key, value, LogTable::put, (table, internalKey, defaultValue) -> table.get(internalKey));
  }
}
