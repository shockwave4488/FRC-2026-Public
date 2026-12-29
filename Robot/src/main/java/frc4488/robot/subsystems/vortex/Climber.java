package frc4488.robot.subsystems.vortex;

import edu.wpi.first.networktables.GenericPublisher;
import edu.wpi.first.networktables.NetworkTableType;
import edu.wpi.first.wpilibj.Servo;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc4488.lib.devices.motors.rev.REVMotor;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.subsystems.leds.RaspberryPiLEDController;
import org.littletonrobotics.junction.Logger;

public class Climber extends ShockwaveSubsystemBase {

  public enum Position {
    UP("ClimberUpPos"),
    DOWN(0),
    DOWN_LIMIT(REVERSE_SOFT_LIMIT),
    BREAK();

    private final String key;
    private Double value;

    private Position(String key) {
      this.key = key;
      this.value = null;
    }

    private Position(double value) {
      this.key = null;
      this.value = value;
    }

    private Position() {
      this.key = null;
      this.value = null;
    }

    private void updateFromPrefs(PreferencesParser prefs) {
      if (value == null && this != BREAK) {
        value = prefs.getDouble(key);
      }
    }

    public double getRadians() {
      return value;
    }
  }

  private static final int CURRENT_LIMIT = 80;
  private static final float REVERSE_SOFT_LIMIT = -0.15f;
  private static final double SERVO_ON = 0;
  private static final double SERVO_OFF = 1;
  private double kP;
  private double kI;
  private double kD;
  private int climberID;

  private final Servo climberServo;
  private int servoID;
  private final REVMotor motor;
  private Position requestedPosition;
  private final GenericPublisher ledPercent;

  public Climber(PreferencesParser prefs) {
    requestedPosition = Position.DOWN;

    updateFromPrefs(prefs);

    motor = REVMotor.create("Climber", climberID, true, true, true);
    climberServo = new Servo(servoID);

    motor.batchConfig(
        () -> {
          motor.configInverted(prefs.getBoolean("ClimberInverted"));
          motor.configStatorCurrentLimit(CURRENT_LIMIT);
          motor.configSoftLimits(REVERSE_SOFT_LIMIT, prefs.getDouble("ClimberSoftLimit"));
          motor.configPID(kP, kI, kD);
        });

    ledPercent =
        RaspberryPiLEDController.TABLE
            .getTopic(VortexLEDModes.TableKeys.CLIMBER_PERCENT)
            .genericPublish(NetworkTableType.kDouble.getValueStr());

    setDefaultCommand(
        getBreakCommand()
            .alongWith(new InstantCommand(() -> setRatchet(true)))
            .withName("Climber Default command"));

    registerMotor(motor);
  }

  public void updateFromPrefs(PreferencesParser prefs) {
    climberID = prefs.tryGetValue(prefs::getInt, "ClimberID", 32);
    servoID = prefs.tryGetValue(prefs::getInt, "ClimberServoID", 0);
    kP = prefs.tryGetValue(prefs::getDouble, "ClimberP", 0.0);
    kI = prefs.tryGetValue(prefs::getDouble, "ClimberI", 0.0);
    kD = prefs.tryGetValue(prefs::getDouble, "ClimberD", 0.0);

    for (Position pos : Position.values()) {
      pos.updateFromPrefs(prefs);
    }
  }

  public void setRequestedPosition(Position position) {
    requestedPosition = position;
    if (position != Position.BREAK) {
      motor.setTargetPosition(position.getRadians());
    }
  }

  public double getRequestedPosition() {
    return requestedPosition == Position.BREAK
        ? getActualPosition()
        : requestedPosition.getRadians();
  }

  public double getActualPosition() {
    return motor.getPosition();
  }

  public Command getMoveToCommand(Position pos) {
    return Commands.startEnd(() -> setRequestedPosition(pos), () -> {}, this)
        .withName("Move Climber [" + pos.getRadians() + "]");
  }

  public Command getBreakCommand() {
    return Commands.startEnd(() -> setRequestedPosition(Position.BREAK), () -> {}, this)
        .withName("Break Climber");
  }

  /** Use to allow the ratchet to release by causing the motor to move to as low as possible */
  public Command getMoveDownCommand() {
    return Commands.startEnd(() -> setRequestedPosition(Position.DOWN_LIMIT), () -> {}, this)
        .withName("Move Climber Down");
  }

  public void setRatchet(boolean engaged) {
    if (engaged) {
      climberServo.set(SERVO_ON);
    } else {
      climberServo.set(SERVO_OFF);
    }
  }

  public double getServoPosition() {
    return climberServo.get();
  }

  @Override
  public void periodic() {
    if (requestedPosition == Position.BREAK) {
      motor.applyNeutralMode(true);
    } else {
      motor.setTargetPosition(requestedPosition.getRadians());
    }
  }

  @Override
  public void zeroSensors() {
    motor.configRelativeZero(0);
  }

  @Override
  public void updateSmartDashboard() {
    LeveledSmartDashboard.INFO.putNumber("Climber Position", getActualPosition());
    LeveledSmartDashboard.INFO.putNumber("Climber Requested Position", getRequestedPosition());
    LeveledSmartDashboard.INFO.putNumber("Climber Current", motor.getStatorCurrent());
    LeveledSmartDashboard.INFO.putNumber("Servo Value", getServoPosition());
    Logger.recordOutput("Position", getActualPosition());
    Logger.recordOutput("Requested Position", requestedPosition.value);

    ledPercent.setDouble(
        RaspberryPiLEDController.getSubsystemPercent(
            getActualPosition(),
            getRequestedPosition(),
            Position.DOWN.getRadians(),
            Position.UP.getRadians()));
  }
}
