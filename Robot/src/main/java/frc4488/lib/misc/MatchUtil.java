package frc4488.lib.misc;

import edu.wpi.first.util.function.BooleanConsumer;
import edu.wpi.first.wpilibj.Alert;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Notifier;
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
      new Alert("Alliance changed please restart robot code", AlertType.kError);
  private static Notifier notifier = new Notifier(MatchUtil::checkAlliance);

  public static void checkAlliance() {
    if (DriverStation.getAlliance().get() != alliance) {
      alert.set(true);
    }
  }

  public enum MatchPhase {
    Autonomous,
    Teleop,
    Test;

    public static MatchPhase getCurrentPhase() {
      if (!DriverStation.isAutonomous()) {
        if (DriverStation.isTest()) {
          return MatchPhase.Test;
        } else {
          return MatchPhase.Teleop;
        }
      } else {
        return MatchPhase.Autonomous;
      }
    }

    public static Optional<MatchPhase> getCurrentPhaseEnabled() {
      return Optional.of(getCurrentPhase()).filter(phase -> DriverStation.isEnabled());
    }
  }

  public static Optional<Boolean> isRealMatch() {
    return inRealMatch;
  }

  public static void onDriverStationConnected() {
    inRealMatch = Optional.of(DriverStation.isFMSAttached());
    uponRealMatchDeterminationFuncs.forEach(func -> func.accept(DriverStation.isFMSAttached()));
    alliance = DriverStation.getAlliance().get();
    notifier.startPeriodic(ALLIANCE_CHECK_PERIOD);
  }

  public static void runOnRealMatchDetermination(BooleanConsumer func) {
    inRealMatch.ifPresentOrElse(func::accept, () -> uponRealMatchDeterminationFuncs.add(func));
  }

  public static void runOnRealMatchDetermination(Runnable func) {
    runOnRealMatchDetermination(realMatch -> func.run());
  }
}
