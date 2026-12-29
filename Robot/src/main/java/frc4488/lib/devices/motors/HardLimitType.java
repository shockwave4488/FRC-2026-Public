package frc4488.lib.devices.motors;

public enum HardLimitType {
  DISABLED,
  NORMALLY_OPEN,
  NORMALLY_CLOSED;

  public boolean isLimiting(boolean triggered) {
    return switch (this) {
      case DISABLED -> false;
      case NORMALLY_OPEN -> triggered;
      case NORMALLY_CLOSED -> !triggered;
    };
  }
}
