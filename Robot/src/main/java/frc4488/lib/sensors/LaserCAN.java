package frc4488.lib.sensors;

import au.grapplerobotics.LaserCan;
import au.grapplerobotics.interfaces.LaserCanInterface;
import au.grapplerobotics.interfaces.LaserCanInterface.Measurement;

public class LaserCAN {
  private final LaserCan lc;

  public LaserCAN(int port) {
    lc = new LaserCan(port);
  }

  public int getDistance() {
    Measurement distance_mm = lc.getMeasurement();
    if (distance_mm == null
        || distance_mm.status != LaserCanInterface.LASERCAN_STATUS_VALID_MEASUREMENT) {
      return Integer.MAX_VALUE;
    } else {
      return distance_mm.distance_mm;
    }
  }
}
