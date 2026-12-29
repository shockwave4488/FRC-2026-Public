package frc4488.lib.sensors.vision;

import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import org.littletonrobotics.junction.Logger;
import org.photonvision.common.hardware.VisionLEDMode;

public abstract class CameraSubsystem extends ShockwaveSubsystemBase implements VisionCamera {
  protected final String name;
  protected final int ipEnding;
  protected final CameraPositionConstants cameraConsts;

  protected SendableChooser<VisionLEDMode> forceLedSelector = new SendableChooser<>();
  protected VisionLEDMode currentLedSelection = forceLedSelector.getSelected();

  public CameraSubsystem(String name, int ipEnding, CameraPositionConstants cameraConsts) {
    this.name = name;
    this.ipEnding = ipEnding;
    this.cameraConsts = cameraConsts;

    String upperName = name.toUpperCase();
    forceLedSelector.setDefaultOption(upperName + "-NormalLedControl", VisionLEDMode.kDefault);
    forceLedSelector.addOption(upperName + "-ForceLedOn", VisionLEDMode.kOn);
    forceLedSelector.addOption(upperName + "-ForceLedOff", VisionLEDMode.kOff);
    forceLedSelector.addOption(upperName + "-LedBlink", VisionLEDMode.kBlink);
    LeveledSmartDashboard.HIGH.putData(upperName + " LED Control", forceLedSelector);
  }

  @Override
  public CameraPositionConstants getCameraPositionConsts() {
    return cameraConsts;
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void updateSmartDashboard() {
    VisionLEDMode ledSelection = forceLedSelector.getSelected();
    if (ledSelection != currentLedSelection) {
      currentLedSelection = ledSelection;
      setLED(ledSelection);
    }
    Logger.recordOutput("/HasTarget" + name, hasTargets());
  }

  public String getName() {
    return name;
  }
}
