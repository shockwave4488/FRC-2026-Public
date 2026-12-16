package frc4488.lib.wpiextensions;

import com.ctre.phoenix6.StatusSignal;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc4488.lib.commands.CommandUtil;
import frc4488.lib.devices.motors.Motor;
import frc4488.lib.hardwareio.GenericIO;
import frc4488.robot.constants.Constants;
import frc4488.robot.subsystems.SStoppable;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Set;

/** Insert comment on what exactly this class does */
public abstract class ShockwaveSubsystemBase extends SubsystemBase implements SStoppable {

  private class SStopCommand extends Command {
    public SStopCommand() {
      if (childRequirements.isEmpty()) {
        addRequirements(ShockwaveSubsystemBase.this);
      } else {
        addRequirements(childRequirements.toArray(Subsystem[]::new));
      }
    }

    @Override
    public String getName() {
      return "S-Stop for " + ShockwaveSubsystemBase.this.getClass().getName();
    }

    public boolean runsWhenDisabled() {
      return true;
    }

    public InterruptionBehavior getInterruptionBehavior() {
      return InterruptionBehavior.kCancelIncoming;
    }

    public boolean isFinished() {
      return !ShockwaveSubsystemBase.this.sStopped;
    }
  }

  public final List<Subsystem> childRequirements;
  private final Set<SStoppable> sStoppables;
  private final Set<GenericIO> genericIO;
  private final Set<Motor> motors;
  private boolean sStopped;

  public ShockwaveSubsystemBase() {
    childRequirements = new ArrayList<>();
    sStoppables = new HashSet<>();
    genericIO = new HashSet<>();
    motors = new HashSet<>();
  }

  protected void registerSStoppables(SStoppable... sStoppables) {
    for (SStoppable sStoppable : sStoppables) {
      this.sStoppables.add(sStoppable);
    }
  }

  protected void registerSStoppable(SStoppable sStoppable) {
    sStoppables.add(sStoppable);
  }

  protected void registerIO(GenericIO... genericIO) {
    for (GenericIO io : genericIO) {
      this.genericIO.add(io);
    }
  }

  protected void registerIO(GenericIO io) {
    genericIO.add(io);
  }

  @SuppressWarnings("unchecked")
  protected <T extends GenericIO & SStoppable> void registerSStoppableIO(T... genericIO) {
    registerSStoppables(genericIO);
    for (GenericIO io : genericIO) {
      this.genericIO.add(io);
    }
  }

  protected <T extends GenericIO & SStoppable> void registerSStoppableIO(T io) {
    registerSStoppable(io);
    genericIO.add(io);
  }

  protected void registerMotors(Motor... motors) {
    registerSStoppableIO(motors);
    for (Motor motor : motors) {
      this.motors.add(motor);
    }
  }

  protected void registerMotor(Motor motor) {
    registerSStoppableIO(motor);
    this.motors.add(motor);
  }

  /** What the subsystem should do while the robot is disabled */
  public void disabledPeriodic() {}

  /**
   * What the subsystem should do upon starting up, replacement of onStart() from our old Loop class
   */
  public void onStart() {
    /*
    for (SStoppable sStoppable : sStoppables) {
      sStoppable.onStart();
    }
    */
  }

  /**
   * What the subsystem should do upon shutting down, replacement of onStop() from our old Loop
   * class
   */
  public void onStop() {
    /*
    for (SStoppable sStoppable : sStoppables) {
      sStoppable.onStop();
    }
    */
  }

  public Set<StatusSignal<?>> getStatusSignals() {
    Set<StatusSignal<?>> signals = new HashSet<>();
    for (GenericIO io : genericIO) {
      Set<StatusSignal<?>> ioSignals = io.getStatusSignals();
      if (ioSignals != null) {
        signals.addAll(ioSignals);
      }
    }
    return signals;
  }

  public void updateInputs() {
    for (GenericIO io : genericIO) {
      io.updateInputs();
    }
  }

  @Override
  public void simulationPeriodic() {
    if (!Constants.IS_REPLAY) {
      nonReplaySimulationPeriodic();
    }
  }

  public void nonReplaySimulationPeriodic() {}

  /** Where all sensors should be zeroed/reset */
  public abstract void zeroSensors();

  /** Where you should update all desired values to Smart Dashboard */
  public abstract void updateSmartDashboard();

  public final void setSStopped(boolean sStopped) {
    if (this.sStopped == sStopped) {
      return;
    }
    this.sStopped = sStopped;
    if (sStopped) {
      // Remove any commands currently using the subsystem
      CommandUtil.forceStop(command -> CommandUtil.isRequiring(command, this));
      // Block commands from using the subsystem in the future by running an uninterruptable command
      CommandScheduler.getInstance().schedule(new SStopCommand());
      onSStop(RobotState.isEnabled());
    } else {
      onSRestart(RobotState.isEnabled());
    }
  }

  @Override
  public void onSStop(boolean robotEnabled) {
    for (SStoppable sStoppable : sStoppables) {
      sStoppable.onSStop(robotEnabled);
    }
  }

  @Override
  public void onSRestart(boolean robotEnabled) {
    for (SStoppable sStoppable : sStoppables) {
      sStoppable.onSRestart(robotEnabled);
    }
  }

  public final boolean isSStopped() {
    return sStopped;
  }

  /**
   * Makes a dummy subsystem that can act as a lock on part of this subsystem's functionality. If
   * you require the parent subsystem, the child requirements are <b>not</b> automatically added
   * too, so commands using those requirements will not be interrupted. If this is the desired
   * behavior, pass the command requiring the whole subsystem into {@link
   * frc4488.lib.commands.CommandUtilMotor#withChildRequirements(edu.wpi.first.wpilibj2.command.Command)
   * withChildRequirements(Command)}.
   */
  protected SubsystemBase childRequirement() {
    SubsystemBase childRequirement = new SubsystemBase() {};
    childRequirements.add(childRequirement);
    return childRequirement;
  }

  public void setCoastMode(boolean coastMode) {
    for (Motor motor : motors) {
      motor.setCoastModeButtonState(coastMode);
    }
  }
}
