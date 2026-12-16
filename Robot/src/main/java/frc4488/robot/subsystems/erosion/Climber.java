package frc4488.robot.subsystems.erosion;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.preferences.PreferencesParser;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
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

    public double getRotations() {
      return value;
    }
  }

  private static final int CURRENT_LIMIT = 60;
  private static final int ZEROING_CURRENT_THRESHOLD = 30;
  private static final int ZEROING_CURRENT_LIMIT = 40;
  private static final float REVERSE_SOFT_LIMIT = -0.15f;
  private double kP;
  private double kI;
  private double kD;
  private int climberID;

  private final TalonFXMotor motor;
  private Position requestedPosition;

  public Climber(PreferencesParser prefs) {
    requestedPosition = Position.DOWN;

    updateFromPrefs(prefs);

    motor = TalonFXMotor.create("Climber/motor", climberID, true, true, true);

    motor.batchConfig(
        () -> {
          motor.configInverted(prefs.getBoolean("ClimberInverted"));
          motor.configStatorCurrentLimit(CURRENT_LIMIT);
          motor.configSoftLimits(REVERSE_SOFT_LIMIT, prefs.getDouble("ClimberSoftLimit"));
          motor.configPID(kP, kI, kD);
        });

    setDefaultCommand(getBreakCommand().withName("Climber Default command"));

    registerMotor(motor);
  }

  public void updateFromPrefs(PreferencesParser prefs) {
    climberID = prefs.tryGetValue(prefs::getInt, "ClimberID", 32);
    kP = prefs.tryGetValue(prefs::getDouble, "ClimberP", 0.0);
    kI = prefs.tryGetValue(prefs::getDouble, "ClimberI", 0.0);
    kD = prefs.tryGetValue(prefs::getDouble, "ClimberD", 0.0);

    for (Position pos : Position.values()) {
      pos.updateFromPrefs(prefs);
    }
  }

  private void setRequestedPosition(Position position) {
    requestedPosition = position;
    if (position != Position.BREAK) {
      motor.setTargetPosition(position.getRotations());
    } else {
      motor.setNeutralMode(true);
    }
  }

  public double getRequestedPosition() {
    return requestedPosition == Position.BREAK
        ? getActualPosition()
        : requestedPosition.getRotations();
  }

  public double getActualPosition() {
    return motor.getPosition();
  }

  public Command getMoveToCommand(Position pos) {
    return Commands.startEnd(() -> setRequestedPosition(pos), () -> {}, this)
        .withName("Move Climber [" + pos.getRotations() + "]");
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

  public Command zeroCommand() {
    return new StartEndCommand(
            () -> {
              motor.configStatorCurrentLimit(ZEROING_CURRENT_LIMIT);
              motor.setPercent(-1);
              motor.enableSoftLimits(false);
            },
            () -> {
              motor.configStatorCurrentLimit(CURRENT_LIMIT);
              motor.setPercent(0);
              motor.configRelativeZero(0);
              motor.enableSoftLimits(true);
            },
            this)
        .withName("Climb zero")
        .until(() -> motor.getStatorCurrent() > ZEROING_CURRENT_THRESHOLD);
  }

  public Command setPercent(int percent) {
    return new StartEndCommand(
            () -> {
              motor.setPercent(percent);
            },
            () -> motor.setPercent(0),
            this)
        .withName("Climb percent");
  }

  @Override
  public void zeroSensors() {
    motor.configRelativeZero(0);
  }

  @Override
  public void updateSmartDashboard() {
    Logger.recordOutput("climber/position", getActualPosition());
    Logger.recordOutput("climber/requestedPosition", getRequestedPosition());
  }

  @Override
  public void periodic() {
    if (requestedPosition != Position.BREAK) {
      motor.setTargetPosition(requestedPosition.getRotations());
    } else {
      motor.setNeutralMode(true);
    }
  }
}
