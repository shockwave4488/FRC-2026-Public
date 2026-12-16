package frc4488.lib.sensors.absoluteencoder;

import frc4488.lib.hardwareio.AbsoluteEncoderIO;

public enum AbsoluteEncoderType {
  CAN,
  MAGNETIC,
  POTENTIOMETER;

  private static final int RESOLUTION = 4096;
  private static final int MAX_MAGNETIC_PULSE = 4095;

  public AbsoluteEncoderIO create(
      int id, String canbus, double offset, boolean inverted, String name) {
    if (this != CAN && !(canbus == null || canbus.equals(""))) {
      throw new IllegalArgumentException("Only CAN encoders support the canbus!");
    }
    return switch (this) {
      case CAN -> AbsoluteEncoderIO.createCan(id, canbus, offset, inverted, name);
      case MAGNETIC -> AbsoluteEncoderIO.createMagnetic(
          id, RESOLUTION, offset, inverted, MAX_MAGNETIC_PULSE, name);
      case POTENTIOMETER -> AbsoluteEncoderIO.createPotentiometer(
          id, RESOLUTION, offset, inverted, name);
    };
  }

  public AbsoluteEncoderIO create(int id, double offset, boolean inverted, String name) {
    return create(id, "", offset, inverted, name);
  }
}
