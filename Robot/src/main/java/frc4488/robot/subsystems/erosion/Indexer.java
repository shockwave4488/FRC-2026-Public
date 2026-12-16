package frc4488.robot.subsystems.erosion;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.logging.LogManager;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import java.util.Optional;

public class Indexer extends ShockwaveSubsystemBase {

  public static enum IndexerMotorState {
    ReverseFull(-12),
    ReverseMedium(-6),
    ReverseCrawl(-4.2),
    Off(0),
    ForwardCrawl(3),
    ForwardMedium(4),
    ForwardFull(12);

    double voltage;

    private IndexerMotorState(double voltage) {
      this.voltage = voltage;
    }
  }

  private static final double FLYWHEEL_STATIC_FRICTION = 0.5;
  private static final double FLYWHEEL_DYNAMIC_FRICTION = 0.5;
  private double targetFeederRPM = 0;
  private IndexerMotorState indexerMotorState = IndexerMotorState.Off;
  private final TalonFXMotor indexerMotor;
  private final TalonFXMotor masterFeeder;
  private final Optional<TalonFXMotor> followerFeeder;
  private static final double INDEXER_MOTOR_CURRENT_LIMIT = 80;
  private static final double INDEXER_SUPPLY_LIMIT = 35;
  private static final double INDEXER_SUPPLY_UPPER_LIMIT = 45;
  private static final double FEEDER_CURRENT_LIMIT = 120;
  private static final double FEEDER_SUPPLY_LIMIT = 35;
  private static final double FEEDER_SUPPLY_UPPER_LIMIT = 45;
  private static final double SHOOTER_P_MULTIPLIER = 1;

  public Indexer(LogManager logger, PreferencesParser prefs) {
    indexerMotor =
        TalonFXMotor.createSimulatable(
            "indexer/indexerMotor",
            prefs.getInt("IndexerMotorID"),
            true,
            true,
            false,
            DCMotor.getNeo550(1),
            0.0002,
            0,
            0.8,
            0.8,
            false,
            false);
    indexerMotor.configInverted(prefs.getBoolean("IndexerInverted"));
    indexerMotor.configStatorCurrentLimit(INDEXER_MOTOR_CURRENT_LIMIT);
    indexerMotor.configSupplyCurrentLimit(INDEXER_SUPPLY_LIMIT, INDEXER_SUPPLY_UPPER_LIMIT, 0.5);
    masterFeeder =
        TalonFXMotor.createSimulatable(
            "indexer/masterFeeder",
            prefs.getInt("IndexerMFeederID"),
            "rio",
            false,
            false,
            false,
            DCMotor.getKrakenX60(1),
            0.1,
            0,
            FLYWHEEL_STATIC_FRICTION,
            FLYWHEEL_DYNAMIC_FRICTION,
            false,
            false);

    double shooterP = prefs.tryGetValue(prefs::getDouble, "ShooterP", 0.1);
    double shooterI = prefs.tryGetValue(prefs::getDouble, "ShooterI", 0.0);
    double shooterD = prefs.tryGetValue(prefs::getDouble, "ShooterD", 0.0);
    double shooterF = prefs.tryGetValue(prefs::getDouble, "ShooterF", 0.0);
    if (!prefs.tryGetValue(prefs::getBoolean, "FeedersSeparated", false)) {
      followerFeeder =
          Optional.of(
              TalonFXMotor.create(
                  "indexer/followerFeeder", prefs.getInt("IndexerFFeederID"), false, false, false));

      followerFeeder.get().configFollow(masterFeeder, true);
    } else {
      followerFeeder = Optional.empty();
    }
    masterFeeder.batchConfig(
        () -> {
          masterFeeder.configPID(shooterP * SHOOTER_P_MULTIPLIER, shooterI, shooterD);
          masterFeeder.configFeedforward(0, shooterF, 0);
          masterFeeder.configInverted(true);
          masterFeeder.configStatorCurrentLimit(FEEDER_CURRENT_LIMIT);
          masterFeeder.configSupplyCurrentLimit(
              FEEDER_SUPPLY_LIMIT, FEEDER_SUPPLY_UPPER_LIMIT, 0.5);
        });

    setDefaultCommand(
        new InstantCommand(
            () -> {
              setIndexerMotorState(IndexerMotorState.Off);
              setFeederRPM(0);
            },
            this));
    registerMotors(indexerMotor, masterFeeder);
    followerFeeder.ifPresent(motor -> registerMotor(motor));

    indexerMotor.onStart();
    masterFeeder.onStart();
    followerFeeder.ifPresent(motor -> motor.onStart());
  }

  public void setIndexerMotorState(IndexerMotorState power) {
    indexerMotorState = power;
  }

  public double getIndexerMotorPower() {
    return indexerMotorState.voltage;
  }

  public void setFeederRPM(double rpm) {
    targetFeederRPM = rpm;
  }

  public Command indexerCommand(IndexerMotorState entryPower) {
    return Commands.startEnd(
        () -> {
          setIndexerMotorState(entryPower);
        },
        () -> {},
        this);
  }

  @Override
  public void onStart() {
    super.onStart();
    indexerMotorState = IndexerMotorState.Off;
    targetFeederRPM = 0;
  }

  @Override
  public void periodic() {
    if (isSStopped()) {
      return;
    }

    if (indexerMotorState == IndexerMotorState.Off) {
      indexerMotor.applyNeutralMode(false);
    } else {
      indexerMotor.setVoltage(indexerMotorState.voltage);
    }

    if (targetFeederRPM != 0) {
      masterFeeder.setTargetVelocity(targetFeederRPM / 60);
    } else {
      masterFeeder.setPercent(0);
    }
  }

  @Override
  public void onStop() {
    super.onStop();
    setIndexerMotorState(Indexer.IndexerMotorState.Off);
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void updateSmartDashboard() {}
}
