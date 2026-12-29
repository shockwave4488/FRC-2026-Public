package frc4488.robot.subsystems.erosion;

import com.ctre.phoenix6.signals.MotorArrangementValue;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.interpolation.InterpolatingDoubleTreeMap;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.util.sendable.SendableBuilder;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc4488.lib.controlsystems.DoneCycleMachine;
import frc4488.lib.controlsystems.DoneCycleMachineConditions.NumberCondition;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.devices.motors.talonfx.TalonFXSMotor;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.logging.LogLevel;
import frc4488.lib.logging.LogManager;
import frc4488.lib.math.EpsilonUtil;
import frc4488.lib.misc.Util;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.constants.Constants2026.FieldConstants;
import frc4488.robot.subsystems.drive.SwerveDrive;
import java.util.Optional;
import java.util.function.Supplier;
import org.littletonrobotics.junction.Logger;

public class Shooter extends ShockwaveSubsystemBase {

  private static final double MAX_SHOOTER_RPM = 4500;

  private static final double FLYWHEEL_STATIC_FRICTION = 0.5;
  private static final double FLYWHEEL_DYNAMIC_FRICTION = 0.5;
  // private final Tuner tuner;
  private double adjustment = 0;
  private final PreferencesParser prefs;
  private double shooterP;
  private double shooterI;
  private double shooterD;
  private double shooterF;
  private double hoodP;
  private double hoodI;
  private double hoodD;
  private double hoodS;

  public final DoneCycleMachine<NumberCondition> flywheelVelocityMachine;
  private static final int MIN_COUNT_CYCLES = 2;
  private static final double ERROR_EPSILON = 240;
  private static final double FLYWHEEL_STATOR_LIMIT = 80;
  private static final double FLYWHEEL_SUPPLY_LIMIT = 40;
  private static final double FLYWHEEL_SUPPLY_UPPER_LIMIT = 60;
  private static final double FLYWHEEL_PRESPIN_SUPPLY_LIMIT = 2;
  private static final double FLYWHEEL_SUPPLY_UPPER_LIMIT_TIME = 0.5;
  private static final double PRESPIN_RPM = 500;
  private static final Rotation2d HOOD_EPSILON = Rotation2d.fromDegrees(1.0);
  public static final Rotation2d HOOD_MINIMUM = Rotation2d.fromDegrees(16.12);
  public static final Rotation2d HOOD_MAXIMUM = Rotation2d.fromDegrees(42.5);
  private static final Rotation2d HOOD_MAX_VELOCITY = Rotation2d.fromRotations(1);
  private static final Rotation2d HOOD_MAX_ACCELERATION = Rotation2d.fromRotations(5);
  private static final Rotation2d HOOD_MAX_JERK = Rotation2d.fromRotations(100);
  private boolean bangBang = false;
  private double targetFlywheelRPM = 0;
  private Rotation2d desiredHoodPosition = new Rotation2d();
  private double dashboardTargetShooterRPM = 0;
  private double hoodTargetDashboard = HOOD_MINIMUM.getDegrees();
  private boolean hoodZeroed = false;
  private final SysIdRoutine flywheelSysId;
  private final SysIdRoutine hoodSysId;

  private final LogManager logger;
  private final TalonFXMotor masterFlywheel;
  private final TalonFXMotor followerFlywheel;
  private final Optional<TalonFXMotor> indexerRoller;
  private final TalonFXSMotor hoodMotor;
  private InterpolatingDoubleTreeMap hubDistanceToRPM = new InterpolatingDoubleTreeMap();
  private InterpolatingDoubleTreeMap distanceToHoodDegrees = new InterpolatingDoubleTreeMap();

  public Shooter(
      int masterFlywheelId,
      int followerFlywheelId,
      int hoodMotorId,
      LogManager logger,
      PreferencesParser prefs) {
    this.logger = logger;

    masterFlywheel =
        TalonFXMotor.createSimulatable(
            "shooter/masterFlywheel",
            masterFlywheelId,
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
    followerFlywheel =
        TalonFXMotor.create("shooter/followerFlywheel", followerFlywheelId, false, false, false);
    followerFlywheel.configFollow(masterFlywheel, true);
    masterFlywheel.configInverted(true);
    if (prefs.tryGetValue(prefs::getBoolean, "FeedersSeparated", false)) {
      indexerRoller =
          Optional.of(
              TalonFXMotor.create(
                  "shooter/rollerFeeder", prefs.getInt("IndexerFFeederID"), false, false, false));
    } else {
      indexerRoller = Optional.empty();
    }

    hoodMotor =
        TalonFXSMotor.createSimulatable(
            "shooter/hood",
            hoodMotorId,
            "rio",
            false,
            false,
            false,
            DCMotor.getMinion(1),
            0.1,
            0,
            FLYWHEEL_STATIC_FRICTION,
            FLYWHEEL_DYNAMIC_FRICTION,
            false,
            false,
            MotorArrangementValue.Minion_JST);

    this.prefs = prefs;
    updateFromPrefs();

    // Assume hood is at minimum position until we have a better way to zero
    hoodMotor.configRelativeZero(HOOD_MINIMUM.getRotations());

    flywheelVelocityMachine =
        new DoneCycleMachine<>(new NumberCondition(() -> this.masterFlywheel.getVelocity() * 60));
    flywheelVelocityMachine
        .getCondition()
        .deviceControlCallback
        .set(rpm -> targetFlywheelRPM = rpm);
    flywheelVelocityMachine.getCondition().doneRange.set(ERROR_EPSILON);
    flywheelVelocityMachine.minDoneCycles.set(MIN_COUNT_CYCLES);
    LeveledSmartDashboard.INFO.putData(flywheelVelocityMachine);

    flywheelSysId = masterFlywheel.createSysId(this);
    hoodSysId = hoodMotor.createSysId(this);

    registerMotors(masterFlywheel, followerFlywheel, hoodMotor);
    setDefaultCommand(
        new StartEndCommand(
            () -> {
              setRPM(PRESPIN_RPM, true);
              setHoodPosition(HOOD_MINIMUM);
              masterFlywheel.configSupplyCurrentLimit(FLYWHEEL_PRESPIN_SUPPLY_LIMIT);
              followerFlywheel.configSupplyCurrentLimit(FLYWHEEL_PRESPIN_SUPPLY_LIMIT);
            },
            () -> {
              masterFlywheel.configSupplyCurrentLimit(
                  FLYWHEEL_SUPPLY_LIMIT,
                  FLYWHEEL_SUPPLY_UPPER_LIMIT,
                  FLYWHEEL_SUPPLY_UPPER_LIMIT_TIME);
              followerFlywheel.configSupplyCurrentLimit(
                  FLYWHEEL_SUPPLY_LIMIT,
                  FLYWHEEL_SUPPLY_UPPER_LIMIT,
                  FLYWHEEL_SUPPLY_UPPER_LIMIT_TIME);
            },
            this));

    setInterpolationPoints();

    masterFlywheel.onStart();
    followerFlywheel.onStart();
    hoodMotor.onStart();
  }

  public void updateFromPrefs() {
    shooterP = prefs.tryGetValue(prefs::getDouble, "ShooterP", 0.1);
    shooterI = prefs.tryGetValue(prefs::getDouble, "ShooterI", 0.0);
    shooterD = prefs.tryGetValue(prefs::getDouble, "ShooterD", 0.0);
    shooterF = prefs.tryGetValue(prefs::getDouble, "ShooterF", 0.0);
    hoodP = prefs.tryGetValue(prefs::getDouble, "HoodP", 0.0);
    hoodI = prefs.tryGetValue(prefs::getDouble, "HoodI", 0.0);
    hoodD = prefs.tryGetValue(prefs::getDouble, "HoodD", 0.0);
    hoodS = prefs.tryGetValue(prefs::getDouble, "HoodS", 0.0);

    updatePIDF();
  }

  private synchronized void updatePIDF() {
    masterFlywheel.batchConfig(
        () -> {
          masterFlywheel.configPID(shooterP, shooterI, shooterD);
          masterFlywheel.configFeedforward(0, shooterF, 0);
          masterFlywheel.configStatorCurrentLimit(FLYWHEEL_STATOR_LIMIT);
          masterFlywheel.configSupplyCurrentLimit(
              FLYWHEEL_SUPPLY_LIMIT, FLYWHEEL_SUPPLY_UPPER_LIMIT, FLYWHEEL_SUPPLY_UPPER_LIMIT_TIME);
        });
    hoodMotor.batchConfig(
        () -> {
          hoodMotor.configPID(hoodP, hoodI, hoodD);
          hoodMotor.configMotionMagic(
              HOOD_MAX_VELOCITY.getRotations(),
              HOOD_MAX_ACCELERATION.getRotations(),
              HOOD_MAX_JERK.getRotations());
          hoodMotor.configGearRatio(prefs.getDouble("HoodGearRatio"));
          hoodMotor.configSoftLimits(HOOD_MINIMUM.getRotations(), HOOD_MAXIMUM.getRotations());
          hoodMotor.configFeedforward(hoodS, 0, 0);
        });
    if (indexerRoller.isPresent()) {
      indexerRoller
          .get()
          .batchConfig(
              () -> {
                indexerRoller.get().configPID(shooterP, shooterI, shooterD);
                indexerRoller.get().configFeedforward(0, shooterF, 0);
                indexerRoller.get().setNeutralMode(false);
              });
    }
  }

  private void setInterpolationPoints() {
    hubDistanceToRPM.put(1.14228, 2400.0);
    hubDistanceToRPM.put(1.5203, 2675.0);
    hubDistanceToRPM.put(1.8034, 2825.0);
    hubDistanceToRPM.put(2.413, 2950.0);
    hubDistanceToRPM.put(2.9607, 3000.0);
    // hubDistanceToRPM.put(3.0226, 3520.0);
    hubDistanceToRPM.put(3.3138, 3200.0);
    hubDistanceToRPM.put(3.6274, 3300.0);
    hubDistanceToRPM.put(4.2618, 3600.0);
    hubDistanceToRPM.put(5.0, 3750.0);

    distanceToHoodDegrees.put(1.14228, 16.12);
    distanceToHoodDegrees.put(1.8034, 17.5);
    distanceToHoodDegrees.put(2.413, 19.7);
    distanceToHoodDegrees.put(2.9607, 20.4);
    // distanceToHoodDegrees.put(3.0226, 20.6);
    distanceToHoodDegrees.put(3.3138, 22.6);
    distanceToHoodDegrees.put(3.6322, 23.4);
    distanceToHoodDegrees.put(4.2618, 24.4);
    distanceToHoodDegrees.put(5.0, 29.0);
  }

  public double getRPMFromHubDistance(double hubDistance) {
    return hubDistanceToRPM.get(hubDistance) + adjustment;
  }

  public double getHoodDegreesFromHubDistance(double hubDistance) {
    return distanceToHoodDegrees.get(hubDistance);
  }

  public void setHoodPosition(Rotation2d desiredHoodPosition) {
    this.desiredHoodPosition = desiredHoodPosition;
    Logger.recordOutput("shooter/hood/desiredPosition", desiredHoodPosition.getRotations());
    hoodMotor.setTargetPosition(desiredHoodPosition.getRotations());
  }

  public double getActualPosition() {
    return hoodMotor.getPosition();
  }

  public void setRPM(double rpm) {
    setRPM(rpm, false);
  }

  public void setRPM(double rpm, boolean bangBang) {
    this.bangBang = bangBang;
    flywheelVelocityMachine.getCondition().setDesiredValue(rpm);
  }

  public double getRPM() {
    return masterFlywheel.getVelocity() * 60;
  }

  public Command staticShoot(Supplier<Double> shooterRPM, Supplier<Rotation2d> hoodAngle) {
    Command shootCommand =
        new StartEndCommand(
            () -> {
              setRPM(shooterRPM.get() + adjustment);
              setHoodPosition(hoodAngle.get());
            },
            () -> {});

    shootCommand.addRequirements(this);
    return shootCommand.withName("Shoot");
  }

  public Command preSpin(SwerveDrive swerve) {
    return new RunCommand(
            () -> {
              double hubDistance =
                  swerve
                      .getOdometry()
                      .getTranslation()
                      .getDistance(FieldConstants.Hub.CENTER.getPos());
              double targetRPM = getRPMFromHubDistance(hubDistance);

              setRPM(targetRPM);
            },
            this)
        .withName("Pre-spin");
  }

  public void setRPMOffset(double offset) {
    SmartDashboard.putNumber("Shooter RPM Offset", offset);
  }

  public boolean isReady() {
    return flywheelVelocityMachine.getStatus().isReady() && hoodReady();
  }

  public boolean hoodReady() {
    return EpsilonUtil.epsilonEquals(
        hoodMotor.getPosition(), desiredHoodPosition.getRotations(), HOOD_EPSILON.getRotations());
  }

  public void logShooterValues(double rpm) {
    logger.getMainLog().println(LogLevel.INFO, "Shot Log: RPM: " + rpm);
  }

  public void stop() {
    setRPM(0);
  }

  @Override
  public void onStart() {
    super.onStart();
    stop();
  }

  @Override
  public void periodic() {
    if (isSStopped()) {
      return;
    }

    if (hoodMotor.getReverseLimitSwitch() && !hoodZeroed) {
      hoodMotor.configRelativeZero(HOOD_MINIMUM.getRotations());
      hoodZeroed = true;
    }
    hoodMotor.setTargetPosition(desiredHoodPosition.getRotations());

    double adjustedRPM = MathUtil.clamp(targetFlywheelRPM, 0, MAX_SHOOTER_RPM);
    double rate = adjustedRPM / 60;
    setTargetVelocity(rate);

    flywheelVelocityMachine.run();
  }

  @Override
  public void onStop() {
    super.onStop();
    stop();
  }

  public boolean hoodAtZero() {
    return hoodMotor.getReverseLimitSwitch();
  }

  private void setTargetVelocity(double rate) {
    if (!bangBang) {
      if (rate != 0) {
        masterFlywheel.setTargetVelocity(rate);
        if (indexerRoller.isPresent()) {
          indexerRoller.get().setTargetVelocity(rate);
        }
      } else {
        // Let flywheel coast instead of forcing it to a rpm of 0
        masterFlywheel.setPercent(0);
        if (indexerRoller.isPresent()) {
          indexerRoller.get().setPercent(0);
        }
      }
    } else {
      if (masterFlywheel.getVelocity() < rate) {
        masterFlywheel.setVoltage(8);
      } else {
        masterFlywheel.setPercent(0);
      }
      if (indexerRoller.isPresent()) {
        indexerRoller.get().applyNeutralMode(false);
      }
    }
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void initSendable(SendableBuilder builder) {
    super.initSendable(builder);

    builder.addDoubleProperty(
        "ShooterP",
        () -> shooterP,
        val -> {
          shooterP = val;
          updatePIDF();
        });
    builder.addDoubleProperty(
        "ShooterI",
        () -> shooterI,
        val -> {
          shooterI = val;
          updatePIDF();
        });
    builder.addDoubleProperty(
        "ShooterD",
        () -> shooterD,
        val -> {
          shooterD = val;
          updatePIDF();
        });
    builder.addDoubleProperty(
        "ShooterF",
        () -> shooterF,
        val -> {
          shooterF = val;
          updatePIDF();
        });
    builder.addDoubleProperty(
        "HoodP",
        () -> hoodP,
        val -> {
          hoodP = val;
          updatePIDF();
        });
    builder.addDoubleProperty(
        "HoodI",
        () -> hoodI,
        val -> {
          hoodI = val;
          updatePIDF();
        });
    builder.addDoubleProperty(
        "HoodD",
        () -> hoodD,
        val -> {
          hoodD = val;
          updatePIDF();
        });
    builder.addDoubleProperty(
        "HoodS",
        () -> hoodS,
        val -> {
          hoodS = val;
          updatePIDF();
        });

    builder.addDoubleProperty(
        "Dashboard TargetShooterRPM",
        () -> dashboardTargetShooterRPM,
        val -> dashboardTargetShooterRPM = Math.min(MAX_SHOOTER_RPM, val));
    builder.addDoubleProperty(
        "Dashboard TargetHood", () -> hoodTargetDashboard, val -> hoodTargetDashboard = val);
  }

  @Override
  public void updateSmartDashboard() {
    LeveledSmartDashboard.INFO.putNumber("Shooter Target Speed", targetFlywheelRPM);
    LeveledSmartDashboard.INFO.putNumber(
        "Shooter Actual Speed", flywheelVelocityMachine.getCondition().getActualValue());
    Logger.recordOutput("shooter/flywheelDesiredRPM", targetFlywheelRPM);
    Logger.recordOutput(
        "shooter/flywheelActualRPM", flywheelVelocityMachine.getCondition().getActualValue());
    Logger.recordOutput("shooter/isReady", this.isReady());
  }

  public void changeAdjustment(double changeAmount) {
    adjustment = MathUtil.clamp(adjustment + changeAmount, -500, 500);
  }

  public void resetAdjustment() {
    adjustment = 0;
  }

  public void addFlywheelSysIdWidgets(GroupWidget group) {
    Util.addSysIdWidgets("Flywheel", group, flywheelSysId);
  }

  public void addHoodSysIdWidgets(GroupWidget group) {
    Util.addSysIdWidgets(
        "hood",
        group,
        hoodSysId,
        (command, reverse) ->
            command.until(
                () ->
                    reverse
                        ? getActualPosition() <= HOOD_MINIMUM.getRotations()
                        : getActualPosition() >= HOOD_MAXIMUM.getRotations()));
  }
}
