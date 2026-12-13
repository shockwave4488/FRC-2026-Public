package frc4488.lib.operator;

import org.wpilib.command2.button.Trigger;

public interface Controller {
  public double getRightX();

  public double getRightY();

  public double getLeftX();

  public double getLeftY();

  public Trigger rightBumper();

  public Trigger leftBumper();

  public double getRightTriggerAxis();

  public double getLeftTriggerAxis();

  public Trigger rightTrigger();

  public Trigger leftTrigger();

  public Trigger rightTrigger(double threshold);

  public Trigger leftTrigger(double threshold);

  public Trigger a();

  public Trigger b();

  public Trigger x();

  public Trigger y();

  public Trigger start();

  public Trigger back();

  public Trigger dpadUp();

  public Trigger dpadDown();

  public Trigger dpadRight();

  public Trigger dpadLeft();

  public void rumble(double strength);
}
