package frc4488.robot.subsystems;

import org.wpilib.hardware.bus.CANPort;
import org.wpilib.hardware.pneumatic.Compressor;
import org.wpilib.hardware.pneumatic.PneumaticsModuleType;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;

public class SmartPCM extends ShockwaveSubsystemBase {

  private final Compressor compressor;

  public SmartPCM(CANPort PCM_ID) {
    compressor = new Compressor(PCM_ID, PneumaticsModuleType.CTRE_PCM);
  }

  public void startCompressor() {
    if (isSStopped()) {
      return;
    }
    compressor.enableDigital();
  }

  public void stopCompressor() {
    compressor.disable();
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void onStart() {
    super.onStart();
    if (isSStopped()) {
      return;
    }
    startCompressor();
  }

  @Override
  public void onStop() {
    super.onStop();
    stopCompressor();
  }

  @Override
  public void onSStop(boolean robotEnabled) {
    super.onSStop(robotEnabled);
    compressor.disable();
  }

  @Override
  public void onSRestart(boolean robotEnabled) {
    super.onSRestart(robotEnabled);
    if (robotEnabled) {
      compressor.enableDigital();
    }
  }
}
