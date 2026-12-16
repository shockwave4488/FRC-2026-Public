package frc4488.lib.sensors.absoluteencoder;

import frc4488.lib.sensors.AnalogSensor;
import frc4488.robot.constants.Constants;

public class Potentiometer extends AnalogSensor implements AbsoluteEncoder {

  private final int resolution;
  private double offset;
  private boolean inverted;

  public Potentiometer(int port, int resolution, double offset, boolean inverted) {
    super(port);
    this.resolution = resolution;
    this.offset = offset;
    this.inverted = inverted;
  }

  public int getTicks() {
    return getValue();
  }

  public double getDouble() {
    return (double) getTicks() / resolution;
  }

  @Override
  public double getAngleRaw() {
    return getDouble() * Constants.TAU * (inverted ? -1 : 1);
  }

  @Override
  public double getOffset() {
    return offset;
  }

  @Override
  public void setOffset(double offset) {
    this.offset = offset;
  }

  /**
   * Note this only effects {@link #getAngle()} and {@link #getAngleRaw()}, not {@link #getTicks()}
   * or {@link #getDouble()}
   */
  @Override
  public void setInverted(boolean inverted) {
    this.inverted = inverted;
  }

  @Override
  public boolean isInverted() {
    return inverted;
  }
}
