package frc4488.lib.hardwareio;

import frc4488.lib.sensors.absoluteencoder.CANEncoder;
import frc4488.lib.sensors.absoluteencoder.MagneticEncoder;
import frc4488.lib.sensors.absoluteencoder.Potentiometer;
import frc4488.robot.constants.Constants;
import org.littletonrobotics.junction.Logger;

public class AbsoluteEncoderIO implements GenericIO {

  protected final String name;
  protected final AbsoluteEncoderIOInputsAutoLogged inputs;

  public AbsoluteEncoderIO(String name) {
    this.name = name;
    inputs = new AbsoluteEncoderIOInputsAutoLogged();
  }

  public void updateInputs() {
    Logger.processInputs(name, inputs);
  }

  public double getAngleRaw() {
    return inputs.angleRaw;
  }

  public double getAngle() {
    return inputs.angle;
  }

  public static AbsoluteEncoderIO createCan(
      int deviceId, String canbus, double offset, boolean inverted, String name) {
    if (Constants.IS_REPLAY) {
      return new AbsoluteEncoderIOReplay(name);
    } else {
      return new AbsoluteEncoderIOReal(new CANEncoder(deviceId, canbus, offset, inverted), name);
    }
  }

  public static AbsoluteEncoderIO createMagnetic(
      int pwmPort,
      double pulsesPerRevolution,
      double offset,
      boolean inverted,
      double maximumPulse,
      String name) {
    if (Constants.IS_REPLAY) {
      return new AbsoluteEncoderIOReplay(name);
    } else {
      return new AbsoluteEncoderIOReal(
          new MagneticEncoder(pwmPort, pulsesPerRevolution, offset, inverted, maximumPulse), name);
    }
  }

  public static AbsoluteEncoderIO createPotentiometer(
      int port, int resolution, double offset, boolean inverted, String name) {
    if (Constants.IS_REPLAY) {
      return new AbsoluteEncoderIOReplay(name);
    } else {
      return new AbsoluteEncoderIOReal(new Potentiometer(port, resolution, offset, inverted), name);
    }
  }
}
