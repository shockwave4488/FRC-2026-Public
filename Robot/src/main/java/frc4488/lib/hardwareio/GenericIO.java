package frc4488.lib.hardwareio;

import com.ctre.phoenix6.StatusSignal;
import java.util.Set;

public interface GenericIO {
  public default Set<StatusSignal<?>> getStatusSignals() {
    return null;
  }

  public void updateInputs();
}
