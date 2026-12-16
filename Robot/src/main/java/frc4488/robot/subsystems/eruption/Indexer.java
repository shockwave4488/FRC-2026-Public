package frc4488.robot.subsystems.eruption;

import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.sensors.DigitalSensor;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Indexer extends ShockwaveSubsystemBase {

  // private final Tuner tuner;
  private double p;
  private double i;
  private double d;
  private double f;

  private static final double TARGET_RPM = 750; // 1000
  private static final double SHOOTING_TARGET_RPM = 1000; // 2000
  private static final double FENDER_TARGET_RPM = 750;
  private static final double REVERSE_RPM = -2000; // -2000
  private static final double PULLEY_RATIO =
      1.5; // real pulley ratio is 3.5 but we tuned everything for when it was ~1.53

  static enum Mode {
    Reverse(REVERSE_RPM),
    Off(0),
    Forward(TARGET_RPM),
    ForwardForFender(FENDER_TARGET_RPM),
    ForwardToFlywheel(SHOOTING_TARGET_RPM);

    double velocity;

    private Mode(double velocity) {
      this.velocity = velocity;
    }
  }

  public static enum IndexerState {
    NoBalls,
    LoadingFirst,
    OneBall,
    LoadingToFlywheel,
    TwoBalls,
    Flushing
  }

  private final StateSupplier state = new StateSupplier();
  private IndexerState indexerState = IndexerState.OneBall;
  private Mode conveyorState = Mode.Off;
  private final DigitalSensor entranceBeamBreak;
  private final DigitalSensor middleBeamBreak;
  private final DigitalSensor flywheelBeamBreak;
  private final TalonFXMotor conveyor;
  private final PreferencesParser prefs;

  public class StateSupplier {
    public IndexerState getState() {
      return indexerState;
    }

    public Mode getConveyorMode() {
      return conveyorState;
    }

    public boolean getEntranceBeamBreak() {
      return entranceBeamBreak.get();
    }

    public boolean getMiddleBeamBreak() {
      return middleBeamBreak.get();
    }

    public boolean getFlywheelBeamBreak() {
      return flywheelBeamBreak.get();
    }
  }

  public Indexer(
      int ConveyorID, int EntranceBBID, int MiddleBBID, int FlywheelBBID, PreferencesParser prefs) {
    conveyor = TalonFXMotor.create("Conveyor", ConveyorID, true, true, true);
    conveyor.configInverted(true);

    entranceBeamBreak = new DigitalSensor(EntranceBBID, false);
    middleBeamBreak = new DigitalSensor(MiddleBBID, false);
    flywheelBeamBreak = new DigitalSensor(FlywheelBBID, false);

    this.prefs = prefs;

    updateFromPrefs();

    registerMotor(conveyor);

    /*
    tuner = new Tuner(this::updateTuner, 2, prefs);

    tuner.addValueFromPrefs("IndexerP", 0);
    tuner.addValueFromPrefs("IndexerI", 0);
    tuner.addValueFromPrefs("IndexerD", 0);
    tuner.addValueFromPrefs("IndexerF", 0);

    tuner.start();
    */
  }

  /*
  public void updateTuner(Map<String, Double> vals) {
    p = vals.get("IndexerP");
    i = vals.get("IndexerI");
    d = vals.get("IndexerD");
    f = vals.get("IndexerF");

    updatePIDF(p, i, d, f);
  }
  */

  private synchronized void updatePIDF(double p, double i, double d, double f) {
    conveyor.batchConfig(
        () -> {
          conveyor.configPID(p, i, d);
          conveyor.configFeedforward(0, f, 0);
        });
  }

  public void updateFromPrefs() {
    p = prefs.tryGetValue(prefs::getDouble, "IndexerP", 0.0);
    i = prefs.tryGetValue(prefs::getDouble, "IndexerI", 0.0);
    d = prefs.tryGetValue(prefs::getDouble, "IndexerD", 0.0);
    f = prefs.tryGetValue(prefs::getDouble, "IndexerF", 0.0);

    updatePIDF(p, i, d, f);
  }

  public StateSupplier getIndexerStates() {
    return state;
  }

  public void recordState(IndexerState state) {
    indexerState = state;
  }

  @Override
  public void onStart() {
    super.onStart();
    conveyorState = Mode.Off;
  }

  @Override
  public void onStop() {
    super.onStop();
    conveyorState = Mode.Off;
  }

  @Override
  public void zeroSensors() {}

  public void spinToShoot() {
    conveyorState = Mode.ForwardToFlywheel;
  }

  public void spinToFenderShoot() {
    conveyorState = Mode.ForwardForFender;
  }

  public void spinForward() {
    conveyorState = Mode.Forward;
  }

  public void spinBackwards() {
    conveyorState = Mode.Reverse;
  }

  public void spinHold() {
    conveyorState = Mode.Off;
  }

  @Override
  public void periodic() {
    if (isSStopped()) {
      return;
    }

    double rate = conveyorState.velocity / 60 * PULLEY_RATIO;
    if (conveyorState == Mode.ForwardForFender) {
      conveyor.setTargetVelocity(rate);
    } else if (conveyorState == Mode.ForwardToFlywheel) {
      conveyor.setPercent(0.5);
    } else if (rate > 0) {
      conveyor.setPercent(0.65);
    } else if (rate < 0) {
      conveyor.setPercent(-0.65);
    } else {
      conveyor.setPercent(0);
    }

    if (!(conveyorState == Mode.Forward || conveyorState == Mode.Off)) {
      indexerState = IndexerState.Flushing;
    }
  }

  @Override
  public void updateSmartDashboard() {
    /*
    double rpm = Math.round(conveyor.getSelectedSensorVelocity());
    rpm *= PULLEY_RATIO * 600 / ENCODER_TICKS_PER_ROTATION;
    SmartDashboard.putNumber("Indexer Conveyor RPM", rpm);
    */
    LeveledSmartDashboard.INFO.putBoolean(
        "Indexer Entrance bb tripped", state.getEntranceBeamBreak());
    LeveledSmartDashboard.INFO.putBoolean("Indexer Middle bb tripped", state.getMiddleBeamBreak());
    LeveledSmartDashboard.INFO.putBoolean(
        "Indexer Flywheel bb tripped", state.getFlywheelBeamBreak());
    LeveledSmartDashboard.INFO.putString("Indexer Subsystem Mode", conveyorState.toString());
    IndexerState numBalls = state.getState();
    LeveledSmartDashboard.INFO.putBoolean(
        "One Ball", numBalls != IndexerState.NoBalls && numBalls != IndexerState.Flushing);
    LeveledSmartDashboard.INFO.putBoolean(
        "Two Balls",
        numBalls == IndexerState.TwoBalls || numBalls == IndexerState.LoadingToFlywheel);
    Logger.recordOutput("MiddleBeamBreak", state.getMiddleBeamBreak());
    Logger.recordOutput("FlywheelBeamBreak", state.getFlywheelBeamBreak());
    Logger.recordOutput("ConveyorState", conveyorState.velocity);
    Logger.recordOutput("ConveyorRPM", (Math.round(conveyor.getVelocity()) * PULLEY_RATIO * 60));
  }
}
