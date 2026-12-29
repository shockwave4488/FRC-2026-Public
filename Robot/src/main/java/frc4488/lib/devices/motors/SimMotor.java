package frc4488.lib.devices.motors;

public interface SimMotor {
  public double getPosition();

  public double getVelocity();

  public double getTorqueVoltage();

  public double getSupplyCurrent();

  public double getTorqueCurrent();

  public void setPosition(double pos);

  public void setVelocity(double vel);

  /**
   * The moment of inertia acting on the outside of the gearbox, regardless of if {@link
   * Motor#configLinearRadius(double)} is called
   *
   * @param value
   * @see #setMass(double)
   */
  public void setMomentOfInertia(double value);

  /**
   * The torque acting on the outside of the gearbox, regardless of if {@link
   * Motor#configLinearRadius(double)} is called
   *
   * @param value
   * @see #setExternalForce(double)
   */
  public void setExternalTorque(double value);

  /**
   * The torque acting on the outside of the gearbox, regardless of if {@link
   * Motor#configLinearRadius(double)} is called
   *
   * @param staticFriction
   * @param dynamicFriction
   * @see #setFrictionForce(double, double)
   */
  public void setFrictionTorque(double staticFriction, double dynamicFriction);

  /**
   * Use {@link Motor#configLinearRadius(double)} first!
   *
   * @param value
   * @see #setMomentOfInertia(double)
   */
  public void setMass(double value);

  /**
   * Use {@link Motor#configLinearRadius(double)} first!
   *
   * @param value
   * @see #setExternalForce(double)
   */
  public void setExternalForce(double value);

  /**
   * Use {@link Motor#configLinearRadius(double)} first!
   *
   * @param staticFriction
   * @param dynamicFriction
   * @see #setFrictionTorque(double, double)
   */
  public void setFrictionForce(double staticFriction, double dynamicFriction);

  public void setMinHardLimitTriggered(boolean value);

  public void setMaxHardLimitTriggered(boolean value);
}
