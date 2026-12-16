package frc4488.robot.subsystems.erosion;

import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.trajectory.TrapezoidProfile.Constraints;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.ConditionalCommand;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc4488.lib.devices.motors.rev.REVMotor;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import org.littletonrobotics.junction.Logger;

public class Intake extends ShockwaveSubsystemBase {

  public static enum RollerSpeed {
    Off(0),
    MediumSpeed(4),
    HighSpeed(12),
    PurgeSpeed(-9),
    Reverse(-8);

    double voltage;

    private RollerSpeed(double voltage) {
      this.voltage = voltage;
    }
  }

  public static enum HopperPosition {
    FullIn(0),
    InlineBumper(9),
    FullOut(32.2);

    public final double position;

    private HopperPosition(double position) {
      this.position = position;
    }
  }

  private final TalonFXMotor rollerMotor;
  private static final double ROLLER_MOTOR_STATOR_CURRENT_LIMIT = 140;
  private static final double ROLLER_MOTOR_SUPPLY_CURRENT_LIMIT = 40;
  private static final double ROLLER_MOTOR_SUPPLY_UPPER_CURRENT_LIMIT = 50;
  private static final double HOPPER_MOTOR_STATOR_CURRENT_LIMIT = 20;
  private static final double HOPPER_MAX_VELOCITY = 270;
  private static final double HOPPER_MAX_ACCELERATION = 540;
  private static final double HOPPER_ZERO_PERCENT = -0.2;
  private final REVMotor hopperMotorLeft;
  private final REVMotor hopperMotorRight;
  private RollerSpeed rollerSpeed = RollerSpeed.Off;
  private boolean hopperZeroed = false;
  private boolean zeroing = false;
  private double overridePercent = 0;
  private final ProfiledPIDController rightPIDController;
  private final ProfiledPIDController leftPIDController;

  public final SubsystemBase rollerRequirement = childRequirement();
  public final SubsystemBase hopperRequirement = childRequirement();

  public Intake(PreferencesParser prefs) {
    rollerMotor =
        TalonFXMotor.createSimulatable(
            "intake/rollerMotor",
            prefs.getInt("IntakeRollerMotorID"),
            true,
            true,
            false,
            DCMotor.getKrakenX60(1),
            0.0002,
            0,
            0.8,
            0.8,
            false,
            false);

    rollerMotor.batchConfig(
        () -> {
          rollerMotor.configInverted(false);
          rollerMotor.configStatorCurrentLimit(ROLLER_MOTOR_STATOR_CURRENT_LIMIT);
          rollerMotor.configSupplyCurrentLimit(
              ROLLER_MOTOR_SUPPLY_CURRENT_LIMIT, ROLLER_MOTOR_SUPPLY_UPPER_CURRENT_LIMIT, 0.5);
          rollerMotor.configFieldOrientedControl(true);
        });

    hopperMotorLeft =
        REVMotor.createSimulatable(
            "intake/hopperMotorLeft",
            prefs.getInt("IntakeHopperMotorLeftID"),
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

    final double p = prefs.getDouble("IntakeHopperMotorP");
    final double i = prefs.getDouble("IntakeHopperMotorI");
    final double d = prefs.getDouble("IntakeHopperMotorD");

    rightPIDController =
        new ProfiledPIDController(
            p, i, d, new Constraints(HOPPER_MAX_VELOCITY, HOPPER_MAX_ACCELERATION));
    leftPIDController =
        new ProfiledPIDController(
            p, i, d, new Constraints(HOPPER_MAX_VELOCITY, HOPPER_MAX_ACCELERATION));

    hopperMotorLeft.batchConfig(
        () -> {
          hopperMotorLeft.configInverted(prefs.getBoolean("IntakeHopperInverted"));
          hopperMotorLeft.configPID(p, i, d);
          hopperMotorLeft.configMaxMotion(HOPPER_MAX_VELOCITY, HOPPER_MAX_ACCELERATION);
          hopperMotorLeft.configStatorCurrentLimit(HOPPER_MOTOR_STATOR_CURRENT_LIMIT);
          hopperMotorLeft.setNeutralMode(false);
        });

    hopperMotorRight =
        REVMotor.createSimulatable(
            "intake/hopperMotorRight",
            prefs.getInt("IntakeHopperMotorRightID"),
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

    hopperMotorRight.batchConfig(
        () -> {
          hopperMotorRight.configInverted(!prefs.getBoolean("IntakeHopperInverted"));
          hopperMotorRight.configPID(p, i, d);
          hopperMotorRight.configMaxMotion(HOPPER_MAX_VELOCITY, HOPPER_MAX_ACCELERATION);
          hopperMotorRight.configStatorCurrentLimit(HOPPER_MOTOR_STATOR_CURRENT_LIMIT);
          hopperMotorRight.setNeutralMode(false);
        });

    // TODO: remove when hall effects work
    hopperMotorLeft.configUseAbsoluteEncoder(false);
    hopperMotorRight.configUseAbsoluteEncoder(false);
    hopperMotorLeft.configRelativeZero(hopperMotorLeft.getPosition());
    hopperMotorRight.configRelativeZero(hopperMotorRight.getPosition());

    leftPIDController.reset(0);
    rightPIDController.reset(0);

    registerMotors(hopperMotorLeft, hopperMotorRight, rollerMotor);

    rollerRequirement.setDefaultCommand(
        new StartEndCommand(() -> setRollerSpeed(RollerSpeed.Off), () -> {}, rollerRequirement));

    hopperRequirement.setDefaultCommand(
        new InstantCommand(
            () -> {
              zeroing = true;
              overridePercent = 0;
            },
            hopperRequirement));

    rollerMotor.onStart();
    hopperMotorLeft.onStart();
    hopperMotorRight.onStart();
  }

  public void setHopperPosition(HopperPosition position) {
    if (position.position != leftPIDController.getGoal().position) {
      leftPIDController.reset(hopperMotorLeft.getPosition());
      rightPIDController.reset(hopperMotorRight.getPosition());
      leftPIDController.setGoal(position.position);
      rightPIDController.setGoal(position.position);
    }
  }

  public double getHopperGoal() {
    return leftPIDController.getGoal().position;
  }

  public void setRollerSpeed(RollerSpeed speed) {
    rollerSpeed = speed;
  }

  @Override
  public void onStart() {
    super.onStart();
    leftPIDController.reset(hopperMotorLeft.getPosition());
    rightPIDController.reset(hopperMotorRight.getPosition());
    leftPIDController.setGoal(hopperMotorLeft.getPosition());
    rightPIDController.setGoal(hopperMotorRight.getPosition());
  }

  public Command zeroHopperCommand(boolean inwards) {
    return new ConditionalCommand(
        new RunCommand(
                () -> {
                  hopperMotorLeft.setPercent(-HOPPER_ZERO_PERCENT);
                  hopperMotorRight.setPercent(-HOPPER_ZERO_PERCENT);
                  zeroing = true;
                },
                hopperRequirement)
            .until(
                () ->
                    hopperMotorLeft.getForwardLimitSwitch()
                        && hopperMotorRight.getForwardLimitSwitch())
            .withTimeout(2.0)
            .finallyDo(
                interrupted -> {
                  if (true) {
                    hopperMotorLeft.configRelativeZero(
                        -HopperPosition.FullOut.position + hopperMotorLeft.getPosition());
                    hopperMotorRight.configRelativeZero(
                        -HopperPosition.FullOut.position + hopperMotorRight.getPosition());
                    leftPIDController.reset(hopperMotorLeft.getPosition());
                    rightPIDController.reset(hopperMotorRight.getPosition());
                    hopperMotorLeft.setVoltage(0);
                    hopperMotorRight.setVoltage(0);
                    hopperZeroed = true;
                  }
                }),
        new RunCommand(
                () -> {
                  hopperMotorLeft.setPercent(HOPPER_ZERO_PERCENT);
                  hopperMotorRight.setPercent(HOPPER_ZERO_PERCENT);
                  zeroing = true;
                },
                hopperRequirement)
            .until(
                () ->
                    hopperMotorLeft.getReverseLimitSwitch()
                        && hopperMotorRight.getReverseLimitSwitch())
            .withTimeout(2.0)
            .finallyDo(
                interrupted -> {
                  if (true) {
                    hopperMotorLeft.configRelativeZero(hopperMotorLeft.getPosition());
                    hopperMotorRight.configRelativeZero(hopperMotorRight.getPosition());
                    leftPIDController.reset(hopperMotorLeft.getPosition());
                    rightPIDController.reset(hopperMotorRight.getPosition());
                    hopperMotorLeft.setVoltage(0);
                    hopperMotorRight.setVoltage(0);
                    hopperZeroed = true;
                  }
                }),
        () -> !inwards);
  }

  // this is not the best way to word it but i cant think of anything else
  /**
   * @return the stator current of either the left or right hopper motor, whichever one is higher
   */
  public double getHopperStatorCurrent() {
    return Math.max(hopperMotorLeft.getStatorCurrent(), hopperMotorRight.getStatorCurrent());
  }

  public void hopperPercentOverride(double percent) {
    zeroing = true;
    overridePercent = percent;
  }

  /**
   * in rotations
   *
   * @return the position of either the left or right hopper motor, whichever one is higher
   */
  public double getHopperPosition() {
    return Math.max(hopperMotorLeft.getPosition(), hopperMotorRight.getPosition());
  }

  @Override
  public void periodic() {
    if (isSStopped()) {
      return;
    }
    if (DriverStation.isDisabled()) {
      leftPIDController.reset(hopperMotorLeft.getPosition());
      rightPIDController.reset(hopperMotorRight.getPosition());
      leftPIDController.setGoal(hopperMotorLeft.getPosition());
      rightPIDController.setGoal(hopperMotorRight.getPosition());
    }
    Logger.recordOutput("hopperZeroed", hopperZeroed);

    rollerMotor.setVoltage(this.rollerSpeed.voltage);
    double leftVolts = leftPIDController.calculate(hopperMotorLeft.getPosition());
    double rightVolts = rightPIDController.calculate(hopperMotorRight.getPosition());
    if (!zeroing) {
      hopperMotorRight.setVoltage(rightVolts);
      hopperMotorLeft.setVoltage(leftVolts);
    } else {
      hopperMotorLeft.setPercent(overridePercent);
      hopperMotorRight.setPercent(overridePercent);
    }

    if (!hopperZeroed
        && hopperMotorLeft.getReverseLimitSwitch()
        && hopperMotorRight.getReverseLimitSwitch()
        && !zeroing) {
      hopperMotorLeft.configRelativeZero(hopperMotorLeft.getPosition());
      hopperMotorRight.configRelativeZero(hopperMotorRight.getPosition());
      hopperZeroed = true;
    }

    if (!hopperZeroed
        && hopperMotorLeft.getForwardLimitSwitch()
        && hopperMotorRight.getForwardLimitSwitch()
        && !zeroing) {
      // TODO: we probably shouldn't have to make these values negative (maybe fix
      // configRelativeZero)
      hopperMotorLeft.configRelativeZero(
          -HopperPosition.FullOut.position + hopperMotorLeft.getPosition());
      hopperMotorRight.configRelativeZero(
          -HopperPosition.FullOut.position + hopperMotorRight.getPosition());
      hopperZeroed = true;
    }

    SmartDashboard.putNumber("leftHopperPos", hopperMotorLeft.getPosition());
    SmartDashboard.putNumber("rightHopperPos", hopperMotorRight.getPosition());
  }

  @Override
  public void onStop() {
    super.onStop();
    setRollerSpeed(RollerSpeed.Off);
    hopperMotorLeft.applyNeutralMode();
    hopperMotorRight.applyNeutralMode();
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void updateSmartDashboard() {}
}
