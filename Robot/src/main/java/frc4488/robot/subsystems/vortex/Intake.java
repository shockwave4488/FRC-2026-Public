package frc4488.robot.subsystems.vortex;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.GenericPublisher;
import edu.wpi.first.networktables.NetworkTableType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc4488.lib.devices.motors.SimMotor;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.hardwareio.DigitalSensorIO;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.subsystems.leds.RaspberryPiLEDController;
import org.littletonrobotics.junction.Logger;

public class Intake extends ShockwaveSubsystemBase {

  private static final double RESISTANCE = -0.01;

  private final TalonFXMotor intakeMotor;
  private final DigitalSensorIO noteSensor;
  private static final int SUPPLY_CURRENT_LIMIT = 40; // In Amps
  private static final double SUPPLY_CURRENT_LIMIT_TIME = 0.02; // In Seconds
  private static final int STATOR_CURRENT_LIMIT = 100; // In Amps
  private RollerState rollerState = RollerState.OFF;
  private int intakeMotorID;
  private int noteSensorID;
  private final GenericPublisher ledPercent;

  public static enum RollerState {
    REVERSE(-10),
    SLOW_REVERSE(-3),
    OFF(0),
    FORWARD(40);

    private double rps;

    private RollerState(double rps) {
      this.rps = rps;
    }
  }

  public Intake(PreferencesParser prefs) {
    updateFromPrefs(prefs);

    intakeMotor =
        TalonFXMotor.createSimulatable(
            "Intake/motor",
            intakeMotorID,
            true,
            true,
            false,
            DCMotor.getFalcon500(1),
            0.001,
            0,
            0,
            0,
            false,
            false);

    intakeMotor.batchConfig(
        () -> {
          intakeMotor.configSupplyCurrentLimit(
              SUPPLY_CURRENT_LIMIT, Double.MAX_VALUE, SUPPLY_CURRENT_LIMIT_TIME);
          intakeMotor.configStatorCurrentLimit(STATOR_CURRENT_LIMIT);
          intakeMotor.configPID(
              prefs.getDouble("IntakeP"), prefs.getDouble("IntakeI"), prefs.getDouble("IntakeD"));
          intakeMotor.configFeedforward(0, prefs.getDouble("IntakeV"), 0);
        });

    noteSensor = DigitalSensorIO.createBeamBreakSensor(noteSensorID, "Intake/BeamBreak");

    ledPercent =
        RaspberryPiLEDController.TABLE
            .getTopic(VortexLEDModes.TableKeys.INTAKE_PERCENT)
            .genericPublish(NetworkTableType.kDouble.getValueStr());

    registerMotor(intakeMotor);
    registerIO(noteSensor);
  }

  private void updateFromPrefs(PreferencesParser prefs) {
    // Defaults are just placeholders for now (same thing with the arbitrary numbers in prefs)
    intakeMotorID = prefs.tryGetValue(prefs::getInt, "IntakeMotorID", 10);
    noteSensorID = prefs.tryGetValue(prefs::getInt, "IntakeNoteSensorID", 5);
  }

  public void setRollerState(RollerState power) {
    rollerState = power;
  }

  private double getRollerPower() {
    return rollerState.rps;
  }

  public Command loadWithSensor() {
    return intakeCommand(RollerState.FORWARD).until(() -> hasNote());
  }

  public Command intakeCommand(RollerState entryPower) {
    return Commands.startEnd(() -> setRollerState(entryPower), () -> {}, this);
  }

  public boolean hasNote() {
    return noteSensor.get();
  }

  @Override
  public void onStart() {
    super.onStart();
    setRollerState(RollerState.OFF);
  }

  @Override
  public void periodic() {
    if (isSStopped()) {
      return;
    }

    if (rollerState == RollerState.OFF) {
      intakeMotor.applyNeutralMode(false);
    } else {
      intakeMotor.setTargetVelocity(rollerState.rps);
    }
  }

  @Override
  public void nonReplaySimulationPeriodic() {
    ((SimMotor) intakeMotor).setExternalTorque(RESISTANCE * intakeMotor.getVelocity());
  }

  @Override
  public void onStop() {
    super.onStop();
    setRollerState(RollerState.OFF);
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void updateSmartDashboard() {
    LeveledSmartDashboard.HIGH.putBoolean("Has Entry Note", hasNote());
    LeveledSmartDashboard.INFO.putNumber("Roller Power", getRollerPower());
    LeveledSmartDashboard.INFO.putNumber("Current Drawn (intake)", intakeMotor.getStatorCurrent());
    LeveledSmartDashboard.INFO.putNumber("Intake Speed", intakeMotor.getVelocity());
    Logger.recordOutput("IntakeRollerPower", getRollerPower());
    Logger.recordOutput("NoteSensor", hasNote());

    ledPercent.setDouble(getRollerPower() / RollerState.FORWARD.rps);
  }
}
