package frc4488.lib.hardwareio;

import com.ctre.phoenix6.StatusSignal;
import frc4488.lib.sensors.absoluteencoder.AbsoluteEncoder;
import java.util.Set;

public class AbsoluteEncoderIOReal extends AbsoluteEncoderIO {

  private final AbsoluteEncoder encoder;

  public AbsoluteEncoderIOReal(AbsoluteEncoder encoder, String name) {
    super(name);
    this.encoder = encoder;
  }

  @Override
  public Set<StatusSignal<?>> getStatusSignals() {
    return encoder.getStatusSignals();
  }

  public void updateInputs() {
    inputs.angleRaw = encoder.getAngleRaw();
    inputs.angle = encoder.getAngle();
    super.updateInputs();
  }
}
