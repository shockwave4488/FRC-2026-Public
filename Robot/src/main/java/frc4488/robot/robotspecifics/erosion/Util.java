package frc4488.robot.robotspecifics.erosion;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import org.littletonrobotics.junction.Logger;

public class Util {

  private static boolean setHubAlwaysActive = false;

  public static void setHubAlwaysActive(boolean isHubAlwaysActive) {
    setHubAlwaysActive = isHubAlwaysActive;
  }

  private static boolean isHubActiveInternal() {
    Logger.recordOutput("setHubAlwaysActive", setHubAlwaysActive);
    if (setHubAlwaysActive) {
      return true;
    }

    // if there is no match going on, then the hub is always active.
    Logger.recordOutput("isHubActiveMatchType", DriverStation.getMatchType());
    if (DriverStation.getMatchType() == DriverStation.MatchType.None) {
      return true;
    }

    // in auto, both hubs are active.
    Logger.recordOutput("isHubActiveAutonomous", DriverStation.isAutonomous());
    if (DriverStation.isAutonomous()) {
      return true;
    }

    double matchTime = DriverStation.getMatchTime();
    String gameMessage = DriverStation.getGameSpecificMessage();
    Logger.recordOutput("isHubActiveMatchTime", matchTime);
    Logger.recordOutput("isHubActiveGameMessage", gameMessage);

    // the game message is supposed to be 'R' or 'B' signaling which team won in auto.
    // if there is no message, then we don't know what to do, so we just say that the hub is active
    // and the driver decides whether to shoot or not.
    if (gameMessage.length() == 0) {
      return true;
    }

    // same as above, continued format checking.
    if (gameMessage.charAt(0) != 'R' && gameMessage.charAt(0) != 'B') {
      return true;
    }

    // determines whether our color is the one that won in auto.
    boolean wonAuto =
        (gameMessage.charAt(0) == 'R')
            == (DriverStation.getAlliance().orElseThrow() == Alliance.Red);
    Logger.recordOutput("isHubActiveAlliance", DriverStation.getAlliance().orElseThrow());

    boolean result;

    // this determines if our hub is active based on what phase we are in currently.
    // matchTime counts down from beginning of teleop to 0.
    if (matchTime >= 130) { // transition
      result = true;
    } else if (matchTime >= 105) { // alliance shift 1
      result = !wonAuto;
    } else if (matchTime >= 80) { // alliance shift 2
      result = wonAuto;
    } else if (matchTime >= 55) { // alliance shift 3
      result = !wonAuto;
    } else if (matchTime >= 30) { // alliance shift 4
      result = wonAuto;
    } else { // endgame
      result = true;
    }
    return result;
  }

  public static boolean isHubActive() {
    final boolean isHubActive = isHubActiveInternal();
    Logger.recordOutput("isHubActive", isHubActive);
    return isHubActive;
  }
}
