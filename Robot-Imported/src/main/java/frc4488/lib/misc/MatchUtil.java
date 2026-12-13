package frc4488.lib.misc;

import org.wpilib.util.function.BooleanConsumer;
import org.wpilib.util.Alert;
import org.wpilib.util.Alert.Level;
import org.wpilib.driverstation.MatchState;
import org.wpilib.driverstation.RobotState;
import org.wpilib.driverstation.Alliance;
import org.wpilib.system.Notifier;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

public class MatchUtil {
  private static final double ALLIANCE_CHECK_PERIOD = 1;

  private MatchUtil() {}

  private static Optional<Boolean> inRealMatch =
      Optional.empty(); // empty Optional if search not finished yet
  private static final List<BooleanConsumer> uponRealMatchDeterminationFuncs = new ArrayList<>();
  private static Alliance alliance;
  private static final Alert alert =
      new Alert("allianceChange", "Alliance changed please restart robot code", Level.HIGH);
  private static Notifier notifier = new Notifier(MatchUtil::checkAlliance);

  public static void checkAlliance() {
    if (MatchState.getAlliance().get() != alliance) {
      alert.set(true);
    }
  }

  public enum MatchPhase {
    Autonomous,
    Teleop,
    Test;

    public static MatchPhase getCurrentPhase() {
      if (!RobotState.isAutonomous()) {
        if (RobotState.isUtility()) {
          return MatchPhase.Test;
        } else {
          return MatchPhase.Teleop;
        }
      } else {
        return MatchPhase.Autonomous;
      }
    }

    public static Optional<MatchPhase> getCurrentPhaseEnabled() {
      return Optional.of(getCurrentPhase()).filter(phase -> RobotState.isEnabled());
    }
  }

  public static Optional<Boolean> isRealMatch() {
    return inRealMatch;
  }

  public static void onDriverStationConnected() {
    inRealMatch = Optional.of(RobotState.isFMSAttached());
    uponRealMatchDeterminationFuncs.forEach(func -> func.accept(RobotState.isFMSAttached()));
    alliance = MatchState.getAlliance().get();
    notifier.startPeriodic(ALLIANCE_CHECK_PERIOD);
  }

  public static void runOnRealMatchDetermination(BooleanConsumer func) {
    inRealMatch.ifPresentOrElse(func::accept, () -> uponRealMatchDeterminationFuncs.add(func));
  }

  public static void runOnRealMatchDetermination(Runnable func) {
    runOnRealMatchDetermination(realMatch -> func.run());
  }
}
