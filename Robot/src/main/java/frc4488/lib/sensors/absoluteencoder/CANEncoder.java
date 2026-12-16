package frc4488.lib.sensors.absoluteencoder;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import edu.wpi.first.units.measure.Angle;
import frc4488.robot.constants.Constants;
import java.util.Set;

public class CANEncoder implements AbsoluteEncoder {

  private final CANcoder cancoder;
  private final MagnetSensorConfigs config;
  private final StatusSignal<Angle> angleSignal;
  private final Set<StatusSignal<?>> signals;

  private double offset;
  private boolean inverted;

  public CANEncoder(int deviceId, String canbus, double offset, boolean inverted) {
    this.cancoder = new CANcoder(deviceId, new CANBus(canbus));
    this.config = new MagnetSensorConfigs();
    this.angleSignal = cancoder.getAbsolutePosition();
    this.signals = Set.of(angleSignal);

    setOffset(offset);
    setInverted(inverted);
  }

  @Override
  public double getAngleRaw() {
    return angleSignal.getValueAsDouble() * Constants.TAU + offset;
  }

  @Override
  public double getOffset() {
    return offset;
  }

  @Override
  public void setOffset(double offset) {
    this.offset = offset;

    cancoder.getConfigurator().apply(config.withMagnetOffset(-offset / Constants.TAU));
  }

  @Override
  public void setInverted(boolean inverted) {
    this.inverted = inverted;

    cancoder
        .getConfigurator()
        .apply(
            config.withSensorDirection(
                inverted
                    ? SensorDirectionValue.Clockwise_Positive
                    : SensorDirectionValue.CounterClockwise_Positive));
  }

  @Override
  public boolean isInverted() {
    return inverted;
  }

  @Override
  public Set<StatusSignal<?>> getStatusSignals() {
    return signals;
  }
}
