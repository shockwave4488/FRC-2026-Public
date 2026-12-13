package frc4488.lib.operator;

import org.wpilib.driverstation.GenericHID.RumbleType;
import org.wpilib.command2.button.CommandXboxController;
import org.wpilib.command2.button.Trigger;

public class XboxController implements Controller {

  private final CommandXboxController controller;

  public XboxController(int port) {
    controller = new CommandXboxController(port);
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
    return controller.rightBumper();
  }

  @Override
  public Trigger leftBumper() {
    return controller.leftBumper();
  }

  @Override
  public double getRightTriggerAxis() {
    return controller.getRightTrigger();
  }

  @Override
  public double getLeftTriggerAxis() {
    return controller.getLeftTrigger();
  }

  @Override
  public Trigger rightTrigger() {
    return controller.rightTrigger();
  }

  @Override
  public Trigger leftTrigger() {
    return controller.leftTrigger();
  }

  @Override
  public Trigger rightTrigger(double threshold) {
    return controller.rightTrigger(threshold);
  }

  @Override
  public Trigger leftTrigger(double threshold) {
    return controller.leftTrigger(threshold);
  }

  @Override
  public Trigger a() {
    return controller.a();
  }

  @Override
  public Trigger b() {
    return controller.b();
  }

  @Override
  public Trigger x() {
    return controller.x();
  }

  @Override
  public Trigger y() {
    return controller.y();
  }

  @Override
  public Trigger start() {
    return controller.menu();
  }

  @Override
  public Trigger back() {
    return controller.view();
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
