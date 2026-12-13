package frc4488.lib.math;

import com.google.gson.Gson;
import com.google.gson.JsonObject;
import org.wpilib.math.system.DCMotor;
import frc4488.lib.preferences.PreferencesParser;
import java.util.HashSet;
import java.util.Set;

public class RobotParameters {
  public static RobotParameters fromPrefs(PreferencesParser prefs) {
    JsonObject json = prefs.tryGetValue(prefs::getJsonObject, "RobotParameters", null);
    if (json == null) {
      return new RobotParameters();
    }
    RobotParameters params = new Gson().fromJson(json, RobotParameters.class);
    params.jsonProvidedParams.addAll(json.keySet());
    return params;
  }

  public final transient Set<String> jsonProvidedParams = new HashSet<>();

  // Default values
  public double Mass = 55;
  public double MomentOfInertia = 10;
  public double WheelRadius = 0.05;
  public double WheelCoefficientOfFriction = 1.6;
  public String WheelMotor = "KrakenX60Foc";
  public double WheelGearing = 6.75;
  public double CouplingGearRatio = 4.5;
  public double WheelCurrentLimit = 120;
  public int WheelNumMotors = 1;

  public DCMotor getWheelMotor() {
    return switch (WheelMotor) {
      case "CIM" -> DCMotor.getCIM(WheelNumMotors);
      case "Vex775Pro" -> DCMotor.getVex775Pro(WheelNumMotors);
      case "NEO" -> DCMotor.getNEO(WheelNumMotors);
      case "MiniCIM" -> DCMotor.getMiniCIM(WheelNumMotors);
      case "Bag" -> DCMotor.getBag(WheelNumMotors);
      case "AndymarkRs775_125" -> DCMotor.getAndymarkRs775_125(WheelNumMotors);
      case "BanebotsRs775" -> DCMotor.getBanebotsRs775(WheelNumMotors);
      case "Andymark9015" -> DCMotor.getAndymark9015(WheelNumMotors);
      case "BanebotsRs550" -> DCMotor.getBanebotsRs550(WheelNumMotors);
      case "Neo550" -> DCMotor.getNeo550(WheelNumMotors);
      case "Falcon500" -> DCMotor.getFalcon500(WheelNumMotors);
      case "Falcon500Foc" -> DCMotor.getFalcon500Foc(WheelNumMotors);
      case "RomiBuiltIn" -> DCMotor.getRomiBuiltIn(WheelNumMotors);
      case "KrakenX60" -> DCMotor.getKrakenX60(WheelNumMotors);
      case "KrakenX60Foc" -> DCMotor.getKrakenX60Foc(WheelNumMotors);
      case "NeoVortex" -> DCMotor.getNeoVortex(WheelNumMotors);
      default -> throw new IllegalStateException("Invalid motor type: " + WheelMotor);
    };
  }
}
