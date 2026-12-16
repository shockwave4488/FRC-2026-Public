package frc4488.lib.controlsystems;

import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc4488.lib.hardwareio.DigitalInputsIO;

public class DigitalInputTrigger {
  private final Trigger trigger;
  private final DigitalInputsIO digitalInput;

  public DigitalInputTrigger(int id, String name) {
    if (id != -1) {
      this.digitalInput = DigitalInputsIO.create(id, name);
      this.trigger = new Trigger(() -> this.digitalInput.get());
    } else {
      this.digitalInput = null;
      this.trigger = new Trigger(() -> true);
    }
  }

  @SuppressFBWarnings("EI_EXPOSE_REP")
  public Trigger get() {
    return this.trigger;
  }
}
