package frc4488.robot.subsystems.supercell;

import com.playingwithfusion.TimeOfFlight;
import edu.wpi.first.math.util.Units;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;
import frc4488.lib.logging.LeveledSmartDashboard;
import frc4488.lib.wpiextensions.ShockwaveSubsystemBase;
import frc4488.robot.constants.Constants2023.RobotConstants.IntakeConstants;
import org.littletonrobotics.junction.Logger;

public class Intake extends ShockwaveSubsystemBase {

  public enum Speed {
    FULL(1.0),
    FAST(0.65),
    SLOW(0.50),
    HOLD(0.1),
    STOPPED(0),
    REV_HOLD(-0.1),
    REV_SLOW(-0.50),
    REV_FAST(-0.65),
    REV_FULL(-1.0);

    private final double value;

    private Speed(double value) {
      this.value = value;
    }

    public double getValue() {
      return value;
    }
  }

  private static final double INTAKE_EDGE_MARGIN = 0.05;
  private final TimeOfFlight timeOfFlight; // Returns range in millimeters, not meters
  private final TalonFXMotor motor;
  private Speed speed = Speed.STOPPED;

  public Intake(int motorPort, int timeOfFlightPort) {
    timeOfFlight = new TimeOfFlight(timeOfFlightPort);

    motor = TalonFXMotor.create("Intake", motorPort, true, true, true);
    motor.configSupplyCurrentLimit(35, 40, 0);

    registerMotor(motor);
  }

  @Override
  public void zeroSensors() {}

  @Override
  public void updateSmartDashboard() {
    LeveledSmartDashboard.INFO.putNumber("Intake > Cone Position", getConePosition());
    LeveledSmartDashboard.INFO.putNumber("Intake > TOF", timeOfFlight.getRange());
    LeveledSmartDashboard.INFO.putNumber("Intake > Motor Current", motor.getStatorCurrent());
    Logger.recordOutput("Intake_Position", this.getConePosition());
    Logger.recordOutput("Intake_Time_Of_Flight", timeOfFlight.getRange());
    Logger.recordOutput("Motor_Current", motor.getStatorCurrent());
  }

  public void setSpeed(Speed speed) {
    if (isSStopped()) {
      return;
    }
    this.speed = speed;
    motor.setPercent(speed.getValue());
  }

  public double getMotorCurrent() {
    return motor.getStatorCurrent();
  }

  public Speed getSpeed() {
    return speed;
  }

  /**
   * @return The position of the cone, relative to the center of the intake
   */
  public double getConePosition() {
    double pos =
        timeOfFlight.getRange() / 1000.0
            - IntakeConstants.FLIGHT_SENSORS_MAX_VALUE / 2
            + Units.inchesToMeters(2.5);
    return Math.min(
        IntakeConstants.FLIGHT_SENSORS_MAX_VALUE / 2,
        Math.max(-IntakeConstants.FLIGHT_SENSORS_MAX_VALUE / 2, pos));
  }

  public boolean isPieceLoaded() {
    return timeOfFlight.getRange() < IntakeConstants.FLIGHT_SENSORS_MAX_VALUE - INTAKE_EDGE_MARGIN;
  }
}
