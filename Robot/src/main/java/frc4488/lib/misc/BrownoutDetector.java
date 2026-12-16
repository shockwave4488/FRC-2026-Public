package frc4488.lib.misc;

import edu.wpi.first.wpilibj.RobotController;
import org.littletonrobotics.junction.Logger;

public class BrownoutDetector {
  private int totalBrownouts = 0;
  private int totalBrownoutCycles = 0;
  private boolean alreadyBrownedOut = false;

  private BrownoutDetector() {}

  private static class BDHolder {
    private static final BrownoutDetector INSTANCE = new BrownoutDetector();
  }

  public void periodic() {
    if (RobotController.isBrownedOut()) {
      totalBrownoutCycles++;
      if (!alreadyBrownedOut) {
        totalBrownouts++;
        alreadyBrownedOut = true;
      }
    } else {
      alreadyBrownedOut = false;
    }
    Logger.recordOutput("brownouts", totalBrownouts);
    Logger.recordOutput("isBrownedOut", RobotController.isBrownedOut());
  }

  public int getTotalBrownouts() {
    return totalBrownouts;
  }

  public int getTotalBrownoutCycles() {
    return totalBrownoutCycles;
  }

  public static BrownoutDetector getInstance() {
    return BDHolder.INSTANCE;
  }
}
