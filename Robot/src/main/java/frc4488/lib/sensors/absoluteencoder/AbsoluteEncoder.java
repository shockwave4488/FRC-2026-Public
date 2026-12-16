package frc4488.lib.sensors.absoluteencoder;

import com.ctre.phoenix6.StatusSignal;
import frc4488.robot.constants.Constants;
import java.util.Set;

public interface AbsoluteEncoder {
  /**
   * Gets the angle in radians without an offset
   *
   * @return Angle in radians
   */
  public double getAngleRaw();

  /**
   * Gets the angle of the encoder in radians with the offset
   *
   * @return Adjusted angle in radians
   */
  public default double getAngle() {
    return (getAngleRaw() - getOffset() + Constants.TAU) % Constants.TAU;
  }

  public double getOffset();

  public void setOffset(double offset);

  /**
   * @param inverted Not inverted is counterclockwise rotation, while inverted is clockwise rotation
   */
  public void setInverted(boolean inverted);

  public boolean isInverted();

  public default Set<StatusSignal<?>> getStatusSignals() {
    return null;
  }
}
