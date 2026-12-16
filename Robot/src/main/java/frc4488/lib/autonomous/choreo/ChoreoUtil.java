package frc4488.lib.autonomous.choreo;

import com.google.gson.JsonElement;
import com.google.gson.JsonObject;

public class ChoreoUtil {

  public static JsonObject createNumberObject(double value, String unit) {
    JsonObject json = new JsonObject();
    json.addProperty("exp", value + " " + unit);
    json.addProperty("val", value);
    return json;
  }

  public static double getNumberFromObject(JsonElement json) {
    if (json.isJsonPrimitive()) {
      return json.getAsDouble();
    }
    return json.getAsJsonObject().get("val").getAsDouble();
  }
}
