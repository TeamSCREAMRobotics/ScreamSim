package com.teamscreamrobotics.screamsim;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.configs.CurrentLimitsConfigs;
import com.ctre.phoenix6.configs.MagnetSensorConfigs;
import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.hardware.CANcoder;
import com.ctre.phoenix6.hardware.CANrange;
import com.ctre.phoenix6.hardware.Pigeon2;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.InvertedValue;
import com.ctre.phoenix6.signals.SensorDirectionValue;
import com.ctre.phoenix6.sim.CANcoderSimState;
import com.ctre.phoenix6.sim.CANrangeSimState;
import com.ctre.phoenix6.sim.ChassisReference;
import com.ctre.phoenix6.sim.Pigeon2SimState;
import com.ctre.phoenix6.sim.TalonFXSimState;

/**
 * CTRE Phoenix 6 devices. The bridge makes its own handle to each by CAN ID and works through its
 * simulation state, so robot code needs no changes.
 *
 * <p>Kept in a class of its own so that a robot project without Phoenix never loads it.
 */
final class PhoenixDevices {
  private PhoenixDevices() {}

  /** The device for a frame key such as "talonfx/3", or null when the kind is not a Phoenix one. */
  static SimBridge.Device create(String kind, String key, int id, String bus) {
    CANBus canBus = new CANBus(bus);
    switch (kind) {
      case "talonfx":
        return new Talon(key, id, canBus);
      case "cancoder":
        return new Encoder(key, id, canBus);
      case "pigeon2":
        return new Gyro(key, id, canBus);
      case "canrange":
        return new Range(key, id, canBus);
      default:
        return null;
    }
  }
  /**
   * Sim orientation follows the motor's invert setting, so a positive voltage and positive rotor
   * motion always mean "forward as robot code sees it".
   */
  static final class Talon implements SimBridge.Device {
    private final String key;
    private final TalonFX device;
    private final TalonFXSimState sim;
    /** Configured stator current limit in amps, or 0 when disabled. */
    volatile double statorLimit;

    public double statorLimit() {
      return statorLimit;
    }

    Talon(String key, int id, CANBus bus) {
      this.key = key;
      device = new TalonFX(id, bus);
      sim = device.getSimState();
    }

    private volatile boolean ready;

    public boolean ready() {
      return ready;
    }

    public String key() {
      return key;
    }

    public int outSlots() {
      return 2;
    }

    public int inSlots() {
      return 2;
    }

    public void read(double[] out, int at) {
      out[at] = sim.getMotorVoltage();
      out[at + 1] = sim.getTorqueCurrent();
    }

    public void write(double[] in, int at, double batteryVolts) {
      sim.setSupplyVoltage(batteryVolts);
      sim.setRawRotorPosition(in[at]);
      sim.setRotorVelocity(in[at + 1]);
    }

    public boolean refreshConfig() {
      MotorOutputConfigs c = new MotorOutputConfigs();
      if (!device.getConfigurator().refresh(c, 0.2).isOK()) return false;
      CurrentLimitsConfigs limits = new CurrentLimitsConfigs();
      if (device.getConfigurator().refresh(limits, 0.2).isOK()) {
        statorLimit = limits.StatorCurrentLimitEnable ? limits.StatorCurrentLimit : 0;
      }
      sim.Orientation =
          c.Inverted == InvertedValue.Clockwise_Positive
              ? ChassisReference.Clockwise_Positive
              : ChassisReference.CounterClockwise_Positive;
      ready = true;
      return true;
    }
  }

  /** The simulator sends true mechanism angle; the magnet offset robot code configured is removed. */
  static final class Encoder implements SimBridge.Device {
    private final String key;
    private final CANcoder device;
    private final CANcoderSimState sim;
    private volatile double offset;

    Encoder(String key, int id, CANBus bus) {
      this.key = key;
      device = new CANcoder(id, bus);
      sim = device.getSimState();
    }

    private volatile boolean ready;

    public boolean ready() {
      return ready;
    }

    public String key() {
      return key;
    }

    public int outSlots() {
      return 0;
    }

    public int inSlots() {
      return 2;
    }

    public void read(double[] out, int at) {}

    public void write(double[] in, int at, double batteryVolts) {
      sim.setSupplyVoltage(batteryVolts);
      sim.setRawPosition(in[at] - offset);
      sim.setVelocity(in[at + 1]);
    }

    public boolean refreshConfig() {
      MagnetSensorConfigs c = new MagnetSensorConfigs();
      if (!device.getConfigurator().refresh(c, 0.2).isOK()) return false;
      offset = c.MagnetOffset;
      sim.Orientation =
          c.SensorDirection == SensorDirectionValue.Clockwise_Positive
              ? ChassisReference.Clockwise_Positive
              : ChassisReference.CounterClockwise_Positive;
      ready = true;
      return true;
    }
  }

  static final class Gyro implements SimBridge.Device {
    private final String key;
    private final Pigeon2SimState sim;

    Gyro(String key, int id, CANBus bus) {
      this.key = key;
      sim = new Pigeon2(id, bus).getSimState();
    }

    public String key() {
      return key;
    }

    public int outSlots() {
      return 0;
    }

    public int inSlots() {
      return 6;
    }

    public void read(double[] out, int at) {}

    public void write(double[] in, int at, double batteryVolts) {
      sim.setSupplyVoltage(batteryVolts);
      sim.setRawYaw(Math.toDegrees(in[at]));
      sim.setPitch(Math.toDegrees(in[at + 1]));
      sim.setRoll(Math.toDegrees(in[at + 2]));
      sim.setAngularVelocityX(Math.toDegrees(in[at + 3]));
      sim.setAngularVelocityY(Math.toDegrees(in[at + 4]));
      sim.setAngularVelocityZ(Math.toDegrees(in[at + 5]));
    }

    public boolean refreshConfig() {
      return true;
    }

    public boolean ready() {
      return true;
    }
  }

  /** The simulator sends the distance; the device works out "detected" from its own threshold. */
  static final class Range implements SimBridge.Device {
    private final String key;
    private final CANrangeSimState sim;

    Range(String key, int id, CANBus bus) {
      this.key = key;
      sim = new CANrange(id, bus).getSimState();
    }

    public String key() {
      return key;
    }

    public int outSlots() {
      return 0;
    }

    public int inSlots() {
      return 1;
    }

    public void read(double[] out, int at) {}

    public void write(double[] in, int at, double batteryVolts) {
      sim.setSupplyVoltage(batteryVolts);
      sim.setDistance(in[at]);
    }

    public boolean refreshConfig() {
      return true;
    }

    public boolean ready() {
      return true;
    }
  }
}
