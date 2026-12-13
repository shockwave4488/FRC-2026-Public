package frc4488.lib.operator;

import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.event.BooleanEvent;
import org.wpilib.command2.CommandScheduler;
import org.wpilib.command2.button.CommandDualShock4Controller;
import org.wpilib.command2.button.Trigger;

public class PlaystationController implements Controller {

  private final CommandDualShock4Controller controller;

  public PlaystationController(int port) {
    controller = new CommandDualShock4Controller(port);
  }

  @Override
  public double getRightX() {
    return controller.getRightX();
  }

  @Override
  public double getRightY() {
    return controller.getRightY();
  }

  @Override
  public double getLeftX() {
    return controller.getLeftX();
  }

  @Override
  public double getLeftY() {
    return controller.getLeftY();
  }

  @Override
  public Trigger rightBumper() {
    return controller.R1();
  }

  @Override
  public Trigger leftBumper() {
    return controller.L1();
  }

  @Override
  public double getRightTriggerAxis() {
    return controller.getR2();
  }

  @Override
  public double getLeftTriggerAxis() {
    return controller.getL2();
  }

  @Override
  public Trigger rightTrigger() {
    return controller.R2();
  }

  @Override
  public Trigger leftTrigger() {
    return controller.L2();
  }

  @Override
  public Trigger rightTrigger(double threshold) {
    return new BooleanEvent(
            CommandScheduler.getInstance().getDefaultButtonLoop(),
            () -> getRightTriggerAxis() > threshold)
        .castTo(Trigger::new);
  }

  @Override
  public Trigger leftTrigger(double threshold) {
    return new BooleanEvent(
            CommandScheduler.getInstance().getDefaultButtonLoop(),
            () -> getLeftTriggerAxis() > threshold)
        .castTo(Trigger::new);
  }

  @Override
  public Trigger a() {
    return controller.cross();
  }

  @Override
  public Trigger b() {
    return controller.circle();
  }

  @Override
  public Trigger x() {
    return controller.square();
  }

  @Override
  public Trigger y() {
    return controller.triangle();
  }

  @Override
  public Trigger start() {
    return controller.options();
  }

  @Override
  public Trigger back() {
    return controller.share();
  }

  @Override
  public Trigger dpadUp() {
    return controller.dpadUp();
  }

  @Override
  public Trigger dpadDown() {
    return controller.dpadDown();
  }

  @Override
  public Trigger dpadRight() {
    return controller.dpadRight();
  }

  @Override
  public Trigger dpadLeft() {
    return controller.dpadLeft();
  }

  @Override
  public void rumble(double strength) {
    controller.getHID().setRumble(RumbleType.LEFT_RUMBLE, strength);
    controller.getHID().setRumble(RumbleType.RIGHT_RUMBLE, strength);
  }
}
