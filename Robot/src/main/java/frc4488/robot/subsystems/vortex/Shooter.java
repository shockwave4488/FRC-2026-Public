package frc4488.robot.subsystems.vortex;

import edu.wpi.first.networktables.GenericPublisher;
import edu.wpi.first.networktables.NetworkTableType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc4488.lib.commands.CommandUtil;
import frc4488.lib.commands.DoneCycleCommand;
import frc4488.lib.controlsystems.DoneCycleMachine;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.misc.Util;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.constants.Constants2024.RobotConstants.ShooterConstants;
import frc4488.robot.subsystems.leds.RaspberryPiLEDController;
import org.littletonrobotics.junction.Logger;

public class Shooter extends ShockwaveSubsystemBase {
  private static final int STATOR_CURRENT_LIMIT = 88; // In Amps
  private static final int SUPPLY_CURRENT_LIMIT = 44; // In Amps
  private static final int SUBWOOFER_SPEED = 100;
  private static final int SUBWOOFER_PREP_SPEED = 40;
  private static final int AMP_SPEED_LOWER = 5;
  private static final int AMP_SPEED_UPPER = 30;
  private static final int REVERSE_SPEED = -10;

  private final TalonFXMotor lowerMotor;
  private final TalonFXMotor upperMotor;
  private double lowerRequestedRPS;
  private double upperRequestedRPS;
  public final double MAX_RPS;
  private final GenericPublisher ledPercent;
  private final SysIdRoutine sysId;

  public Shooter(PreferencesParser prefs) {
    MAX_RPS = prefs.getDouble("ShooterMaxRPS");

    lowerMotor =
        TalonFXMotor.create("Lower Shooter", prefs.getInt("LowerFlywheelID"), false, false, false);
    upperMotor =
        TalonFXMotor.create("Upper Shooter", prefs.getInt("UpperFlywheelID"), false, false, false);

    for (TalonFXMotor motor : new TalonFXMotor[] {lowerMotor, upperMotor}) {
      motor.batchConfig(
          () -> {
            motor.configInverted(prefs.getBoolean("ShooterInverted"));
            motor.configSupplyCurrentLimit(SUPPLY_CURRENT_LIMIT);
            motor.configStatorCurrentLimit(STATOR_CURRENT_LIMIT);
            motor.configPID(
                prefs.getDouble("ShooterP"),
                prefs.getDouble("ShooterI"),
                prefs.getDouble("ShooterD"));
            motor.configFeedforward(
                prefs.getDouble("ShooterS"),
                prefs.getDouble("ShooterV"),
                prefs.getDouble("ShooterA"));
          });
    }

    ledPercent =
        RaspberryPiLEDController.TABLE
            .getTopic(VortexLEDModes.TableKeys.SHOOTER_PERCENT)
            .genericPublish(NetworkTableType.kDouble.getValueStr());

    registerMotors(lowerMotor, upperMotor);

    sysId = lowerMotor.createSysId(this);
  }

  public void setRPS(double RPS) {
    setRPS(RPS, RPS);
  }

  public void setRPS(double lowerRPS, double upperRPS) {
    lowerRequestedRPS = Math.signum(lowerRPS) * Math.min(Math.abs(lowerRPS), MAX_RPS);
    upperRequestedRPS = Math.signum(upperRPS) * Math.min(Math.abs(upperRPS), MAX_RPS);
    lowerMotor.setTargetVelocity(lowerRequestedRPS);
    upperMotor.setTargetVelocity(upperRequestedRPS);
  }

  public void coastOut() {
    lowerRequestedRPS = 0;
    upperRequestedRPS = 0;
    lowerMotor.applyNeutralMode(false);
    upperMotor.applyNeutralMode(false);
  }

  public void brake() {
    lowerMotor.applyNeutralMode(true);
    upperMotor.applyNeutralMode(true);
  }

  public Command shootSubwooferCommand() {
    return CommandUtil.indefiniteInstantCommand(() -> setRPS(SUBWOOFER_SPEED), this);
  }

  public Command prepSubwooferCommand() {
    return CommandUtil.indefiniteInstantCommand(() -> setRPS(SUBWOOFER_PREP_SPEED), this);
  }

  public Command shootAmpCommand() {
    return CommandUtil.indefiniteInstantCommand(
        () -> setRPS(AMP_SPEED_LOWER, AMP_SPEED_UPPER), this);
  }

  public Command reverseCommand() {
    return CommandUtil.indefiniteInstantCommand(() -> setRPS(REVERSE_SPEED), this);
  }

  public void addSysIdWidgets(GroupWidget group) {
    Util.addSysIdWidgets("Lower Shooter", group, sysId);
  }

  public double getLowerRPS() {
    return lowerMotor.getVelocity();
  }

  public double getUpperRPS() {
    return upperMotor.getVelocity();
  }

  public boolean isStable(boolean requireAbove, boolean subwoofer) {
    double threshold =
        (subwoofer ? ShooterConstants.THRESHOLD_SUBWOOFER : ShooterConstants.THRESHOLD);
    if (requireAbove) {
      return Util.isInOneSidedRangeWithThreshold(getLowerRPS(), lowerRequestedRPS, threshold)
          && Util.isInOneSidedRangeWithThreshold(getUpperRPS(), upperRequestedRPS, threshold);
    } else {
      return Util.isInRangeWithThreshold(getLowerRPS(), lowerRequestedRPS, threshold)
          && Util.isInRangeWithThreshold(getUpperRPS(), upperRequestedRPS, threshold);
    }
  }

  public Command detectCurrentSpikeCommand() {
    return new DoneCycleCommand<>(new InstantCommand(), true)
        .withDoneCycles(
            DoneCycleMachine.supplierWithMinCycles(
                () ->
                    ((upperMotor.getTorqueCurrent() >= 20)
                        && (lowerMotor.getTorqueCurrent() >= 20)),
                2))
        .andThen(
            new DoneCycleCommand<>(new InstantCommand(), true)
                .withDoneCycles(
                    DoneCycleMachine.supplierWithMinCycles(
                        () ->
                            upperMotor.getTorqueCurrent() < 10
                                && lowerMotor.getTorqueCurrent() < 10,
                        2)));
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void updateSmartDashboard() {
    LeveledSmartDashboard.INFO.putNumber(
        "Current Drawn (shooter upper)", upperMotor.getSupplyCurrent());
    LeveledSmartDashboard.INFO.putNumber(
        "Current Drawn (shooter lower)", lowerMotor.getSupplyCurrent());
    LeveledSmartDashboard.INFO.putNumber("Shooter RPS (upper)", getUpperRPS());
    LeveledSmartDashboard.INFO.putNumber("Shooter RPS (lower)", getLowerRPS());
    Logger.recordOutput("Lower Requested RPS", lowerRequestedRPS);
    Logger.recordOutput("Lower RPS", getLowerRPS());
    Logger.recordOutput("Upper Requested RPS", upperRequestedRPS);
    Logger.recordOutput("Upper RPS", getUpperRPS());

    ledPercent.setDouble(
        RaspberryPiLEDController.getSubsystemPercent(
            getLowerRPS(), lowerRequestedRPS, 0, SUBWOOFER_SPEED));
  }
}
