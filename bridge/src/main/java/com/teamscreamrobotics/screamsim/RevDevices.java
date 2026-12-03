package com.teamscreamrobotics.screamsim;

import com.revrobotics.spark.SparkBase;
import com.revrobotics.spark.SparkSim;
import edu.wpi.first.math.system.plant.DCMotor;
import java.util.Map;
import java.util.concurrent.ConcurrentHashMap;

/**
 * REV SPARK MAX and SPARK Flex. The simulated controller runs its own control loops, limits and
 * followers inside REVLib; the bridge steps it, sends the voltage it applies to the simulator and
 * writes the simulator's rotor position and speed back to its encoder.
 *
 * <p>Kept in a class of its own so that a robot project without REVLib never loads it.
 */
final class RevDevices {
  private RevDevices() {}

  private static final Map<Integer, SparkBase> registered = new ConcurrentHashMap<>();

  static void register(Object spark) {
    if (spark instanceof SparkBase) registered.put(((SparkBase) spark).getDeviceId(), (SparkBase) spark);
  }

  /** The device for a registered SPARK, or null when robot code has not registered that CAN ID. */
  static SimBridge.Device create(String key, int id) {
    SparkBase spark = registered.get(id);
    return spark == null ? null : new Spark(key, spark);
  }

  private static final class Spark implements SimBridge.Device {
    private final String key;
    private final SparkSim sim;
    private double lastRotations = Double.NaN;
    private double rotations;
    private double rps;
    private long lastNanos;

    Spark(String key, SparkBase spark) {
      this.key = key;
      // The motor model here is not used for physics: the simulator has the real one.
      sim = new SparkSim(spark, DCMotor.getNEO(1));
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
      // Step the simulated controller on every pass, new sensor frame or not, so its closed loops
      // keep running at a steady rate.
      long now = System.nanoTime();
      double dt = lastNanos == 0 ? 0.004 : Math.min((now - lastNanos) * 1e-9, 0.05);
      lastNanos = now;
      double velocityFactor = sim.getRelativeEncoderSim().getVelocityConversionFactor();
      double positionFactor = sim.getRelativeEncoderSim().getPositionConversionFactor();
      // iterate() moves the encoder on by speed times time. The simulator's own count is the true
      // one, so put the encoder where that says: as a change, which keeps any zeroing robot code did.
      double before = sim.getPosition();
      sim.iterate(rps * 60 * velocityFactor, sim.getBusVoltage(), dt);
      double moved = Double.isNaN(lastRotations) ? 0 : rotations - lastRotations;
      lastRotations = rotations;
      sim.setPosition(before + moved * positionFactor);
      out[at] = sim.getAppliedOutput() * sim.getBusVoltage();
      out[at + 1] = sim.getMotorCurrent();
    }

    public void write(double[] in, int at, double batteryVolts) {
      sim.setBusVoltage(batteryVolts);
      rotations = in[at];
      rps = in[at + 1];
    }

    public boolean refreshConfig() {
      return true;
    }

    public boolean ready() {
      return true;
    }

    public double statorLimit() {
      return 0;
    }
  }
}