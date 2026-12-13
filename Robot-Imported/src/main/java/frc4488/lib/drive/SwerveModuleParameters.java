package frc4488.lib.drive;

import com.google.gson.Gson;
import com.google.gson.JsonElement;
import com.google.gson.JsonObject;
import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import frc4488.lib.devices.motors.MotorType;
import frc4488.lib.math.RobotParameters;
import frc4488.lib.sensors.absoluteencoder.AbsoluteEncoderType;

@SuppressFBWarnings("PA_PUBLIC_PRIMITIVE_ATTRIBUTE")
public class SwerveModuleParameters {
  public enum ModulePosition {
    // Order is important (used by Path Planner)
    FRONT_LEFT("FrontLeft", "Front Left"),
    FRONT_RIGHT("FrontRight", "Front Right"),
    BACK_LEFT("BackLeft", "Back Left"),
    BACK_RIGHT("BackRight", "Back Right");

    private final String compressedName;
    private final String expandedName;

    private ModulePosition(String compressedName, String expandedName) {
      this.compressedName = compressedName;
      this.expandedName = expandedName;
    }

    public String getCompressedName() {
      return compressedName;
    }

    public String getExpandedName() {
      return expandedName;
    }
  }

  public static SwerveModuleParameters[] getAllFromJson(JsonObject json, RobotParameters params) {
    return json.entrySet().stream()
        .map(entry -> getFromJson(ModulePosition.valueOf(entry.getKey()), entry.getValue(), params))
        .toArray(SwerveModuleParameters[]::new);
  }

  public static SwerveModuleParameters getFromJson(
      ModulePosition pos, JsonElement json, RobotParameters params) {
    SwerveModuleParameters parameters = new Gson().fromJson(json, SwerveModuleParameters.class);
    parameters.Position = pos;
    parameters.fillDefaults(params);
    return parameters;
  }

  public MotorType MotorType;
  public AbsoluteEncoderType EncoderType;

  public String CanBus = ""; // Defaults to "rio"

  public int DriveMotorId;
  public int TurnMotorId;

  public int EncoderId;
  public double EncoderZero;

  public Double DriveGearRatio;
  public double TurnGearRatio;
  public Double CouplingGearRatio;

  public ModulePosition Position;
  public double X;
  public double Y;

  public void fillDefaults(RobotParameters params) {
    if (DriveGearRatio == null) {
      if (!params.jsonProvidedParams.contains("WheelGearing")) {
        throw new IllegalStateException(
            "Swerve module gear ratio is unknown! Either add SwerveParameters."
                + Position.name()
                + ".driveGearRatio OR RobotParameters.WheelGearing");
      }
      DriveGearRatio = params.WheelGearing;
    }
    if (CouplingGearRatio == null) {
      if (!params.jsonProvidedParams.contains("CouplingGearRatio")) {
        throw new IllegalStateException(
            "Swerve module coupling ratio is unknown! Either add SwerveParameters."
                + Position.name()
                + ".couplingGearRatio OR RobotParameters.CouplingGearRatio");
      }
      CouplingGearRatio = params.CouplingGearRatio;
    }
  }
}
