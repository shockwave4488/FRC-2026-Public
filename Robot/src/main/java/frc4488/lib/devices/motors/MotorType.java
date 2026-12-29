package frc4488.lib.devices.motors;

import edu.wpi.first.math.system.plant.DCMotor;
import frc4488.lib.devices.motors.rev.REVMotor;
import frc4488.lib.devices.motors.talonfx.TalonFXMotor;

public enum MotorType {
  TALON_FX,
  REV;

  public Motor create(
      String name,
      int motorID,
      String canbus,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake) {
    if (this == REV && !(canbus == null || canbus.equals("") || canbus.equals("rio"))) {
      throw new IllegalArgumentException("Rev motors only support the main canbus!");
    }
    return switch (this) {
      case TALON_FX -> TalonFXMotor.create(
          name, motorID, canbus, disabledBrake, enabledBrake, sStoppedBrake);
      case REV -> REVMotor.create(name, motorID, disabledBrake, enabledBrake, sStoppedBrake);
    };
  }

  public Motor create(
      String name,
      int motorID,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake) {
    return create(name, motorID, "", disabledBrake, enabledBrake, sStoppedBrake);
  }

  public Motor createSimulatable(
      String name,
      int motorID,
      String canbus,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake,
      DCMotor motor,
      double momentOfInertia,
      double externalTorque,
      double staticFriction,
      double dynamicFriction,
      boolean minHardLimitTriggered,
      boolean maxHardLimitTriggered) {
    if (this == REV && !(canbus == null || canbus.equals("") || canbus.equals("rio"))) {
      throw new IllegalArgumentException("Rev motors only support the main canbus!");
    }
    return switch (this) {
      case TALON_FX -> TalonFXMotor.createSimulatable(
          name,
          motorID,
          canbus,
          disabledBrake,
          enabledBrake,
          sStoppedBrake,
          motor,
          momentOfInertia,
          externalTorque,
          staticFriction,
          dynamicFriction,
          minHardLimitTriggered,
          maxHardLimitTriggered);
      case REV -> REVMotor.createSimulatable(
          name,
          motorID,
          disabledBrake,
          enabledBrake,
          sStoppedBrake,
          motor,
          momentOfInertia,
          externalTorque,
          staticFriction,
          dynamicFriction,
          minHardLimitTriggered,
          maxHardLimitTriggered);
    };
  }

  public Motor createSimulatable(
      String name,
      int motorID,
      boolean disabledBrake,
      boolean enabledBrake,
      boolean sStoppedBrake,
      DCMotor motor,
      double momentOfInertia,
      double externalTorque,
      double staticFriction,
      double dynamicFriction,
      boolean minHardLimitTriggered,
      boolean maxHardLimitTriggered) {
    return createSimulatable(
        name,
        motorID,
        "",
        disabledBrake,
        enabledBrake,
        sStoppedBrake,
        motor,
        momentOfInertia,
        externalTorque,
        staticFriction,
        dynamicFriction,
        minHardLimitTriggered,
        maxHardLimitTriggered);
  }
}
