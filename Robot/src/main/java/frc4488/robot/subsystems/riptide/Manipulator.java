package frc4488.robot.subsystems.riptide;

import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.networktables.GenericPublisher;
import edu.wpi.first.networktables.NetworkTableType;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import frc4488.lib.commands.DoneCycleCommand;
import frc4488.lib.controlsystems.DoneCycleMachine;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.devices.motors.Motor;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.hardwareio.LaserCANIO;
import frc4488.lib.misc.Util;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.subsystems.leds.RaspberryPiLEDController;
import org.littletonrobotics.junction.Logger;

public class Manipulator extends ShockwaveSubsystemBase {
  public static enum RollerState {
    IN_CORAL_FORWARD(0.25, false),
    IN_CORAL_BACKWARD(-0.25, false),
    OUT_CORAL_FORWARD(-0.2, false),
    OUT_CORAL_BACKWARD(0.2, false),
    OUT_CORAL_L1(-0.3, -0.1, false),
    IN_ALGAE(0.35, true),
    OUT_ALGAE(0.05, false),
    OFF(0, 0.35);

    private final double leftCoralPercent;
    private final double rightCoralPercent;
    private final double algaePercent;
    private final Boolean hasAlgae;

    private RollerState(double coralPercent, double algaePercent) {
      this.leftCoralPercent = coralPercent;
      this.rightCoralPercent = coralPercent;
      this.algaePercent = algaePercent;
      this.hasAlgae = null;
    }

    private RollerState(double percent, boolean hasAlgae) {
      this.leftCoralPercent = percent;
      this.rightCoralPercent = percent;
      this.algaePercent = percent;
      this.hasAlgae = hasAlgae;
    }

    private RollerState(double leftCoralPercent, double rightCoralPercent, double algaePercent) {
      this.leftCoralPercent = leftCoralPercent;
      this.rightCoralPercent = rightCoralPercent;
      this.algaePercent = algaePercent;
      this.hasAlgae = null;
    }

    private RollerState(double leftCoralPercent, double rightCoralPercent, boolean hasAlgae) {
      if (hasAlgae) {
        throw new IllegalArgumentException("hasAlgae must be false!");
      }
      this.leftCoralPercent = leftCoralPercent;
      this.rightCoralPercent = rightCoralPercent;
      this.algaePercent = 0;
      this.hasAlgae = hasAlgae;
    }
  }

  private static final int ALGAE_INTAKE_CURRENT_CYCLES_COUNT = 12;
  private static final int ALGAE_INTAKE_CURRENT = 50;
  private static final int CORAL_INTAKE_DISTANCE = 100; // In mm
  private static final int CORAL_INTAKE_LASER_CYCLES_COUNT = 1;
  private static final int CORAL_OUTTAKE_LASER_CYCLES_COUNT = 20;
  private static final double GEAR_BOX_REDUCTION = 4;
  private static final int STATOR_CURRENT_LIMIT = 75;

  private final TalonFXMotor leftMotor;
  private final TalonFXMotor rightMotor;
  private final SysIdRoutine sysId;
  private RollerState rollerState = RollerState.OFF;
  private boolean hasAlgae;

  private final LaserCANIO laserCAN;

  private final GenericPublisher ledPercent;

  public Manipulator(PreferencesParser prefs) {
    leftMotor =
        TalonFXMotor.createSimulatable(
            "manipulator/left",
            prefs.getInt("LeftManipulatorID"),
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
    rightMotor =
        TalonFXMotor.createSimulatable(
            "manipulator/right",
            prefs.getInt("RightManipulatorID"),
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

    laserCAN = LaserCANIO.create(prefs.getInt("LaserCanID"), "Manipulator/LaserCan");

    rightMotor.configInverted(true);
    for (Motor motor : new Motor[] {leftMotor, rightMotor}) {
      motor.batchConfig(
          () -> {
            motor.configGearRatio(GEAR_BOX_REDUCTION);
            motor.configStatorCurrentLimit(STATOR_CURRENT_LIMIT);
          });
    }

    registerMotors(leftMotor, rightMotor);
    registerIO(laserCAN);

    setDefaultCommand(powerCommand(RollerState.OFF));

    sysId = leftMotor.createSysId(this);

    ledPercent =
        RaspberryPiLEDController.TABLE
            .getTopic(RiptideLEDModes.TableKeys.MANIPULATOR_PERCENT)
            .genericPublish(NetworkTableType.kDouble.getValueStr());
  }

  private Command powerCommand(RollerState entryPower) {
    return Commands.startEnd(() -> setRollerState(entryPower), () -> {}, this)
        .withName("Intake Power [" + entryPower + "]");
  }

  public Command stopCommand() {
    return powerCommand(RollerState.OFF);
  }

  public Command intakeAlgaeCommand() {
    return new DoneCycleCommand<>(powerCommand(RollerState.IN_ALGAE), true)
        .withDoneCycles(
            DoneCycleMachine.supplierWithMinCycles(
                () -> leftMotor.getStatorCurrent() > ALGAE_INTAKE_CURRENT,
                ALGAE_INTAKE_CURRENT_CYCLES_COUNT))
        .withName("Algae Intake");
  }

  public Command outtakeAlgaeCommand() {
    return powerCommand(RollerState.OUT_ALGAE).withTimeout(0.5).withName("Outtake Algae");
  }

  public boolean isCoralInIntake() {
    return laserCAN.getDistance() < CORAL_INTAKE_DISTANCE;
  }

  public Command intakeCoralCommand(boolean backward) {
    return new DoneCycleCommand<>(intakeCoralBlindCommand(backward), true)
        .withDoneCycles(
            DoneCycleMachine.supplierWithMinCycles(
                () -> isCoralInIntake(), CORAL_INTAKE_LASER_CYCLES_COUNT))
        .withName("Intake Coral [backward=" + backward + "]");
  }

  public Command intakeCoralBlindCommand(boolean backward) {
    return powerCommand(backward ? RollerState.IN_CORAL_BACKWARD : RollerState.IN_CORAL_FORWARD)
        .withName("Intake Coral Blind [backward=" + backward + "]");
  }

  public Command outtakeCoralCommand(boolean backward, boolean l1) {
    return new DoneCycleCommand<>(outtakeCoralBlindCommand(backward, l1), true)
        .withDoneCycles(
            DoneCycleMachine.supplierWithMinCycles(
                () -> !isCoralInIntake(), CORAL_OUTTAKE_LASER_CYCLES_COUNT))
        .withName("Outtake Coral [backward=" + backward + "]");
  }

  public Command outtakeCoralBlindCommand(boolean backward, boolean l1) {
    return powerCommand(
            l1
                ? RollerState.OUT_CORAL_L1
                : (backward ? RollerState.OUT_CORAL_BACKWARD : RollerState.OUT_CORAL_FORWARD))
        .withName("Outtake Coral Blind [backward=" + backward + "]");
  }

  public void addSysIdWidgets(GroupWidget group) {
    Util.addSysIdWidgets("Manipulator", group, sysId);
  }

  private void setRollerState(RollerState power) {
    rollerState = power;
    if (power.hasAlgae != null) {
      hasAlgae = power.hasAlgae;
    }
  }

  public double getLeftRollerPower() {
    return hasAlgae ? rollerState.algaePercent : rollerState.leftCoralPercent;
  }

  public double getRightRollerPower() {
    return hasAlgae ? rollerState.algaePercent : rollerState.rightCoralPercent;
  }

  public boolean hasAlgae() {
    return hasAlgae;
  }

  @Override
  public void periodic() {
    leftMotor.setPercent(getLeftRollerPower());
    rightMotor.setPercent(getRightRollerPower());
  }

  @Override
  public void onStart() {
    super.onStart();
    setRollerState(RollerState.OFF);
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
    Logger.recordOutput("manipulator/left power", getLeftRollerPower());
    Logger.recordOutput("manipulator/right power", getRightRollerPower());
    ledPercent.setDouble(Math.abs(getRightRollerPower()) / RollerState.IN_ALGAE.algaePercent);
  }
}
