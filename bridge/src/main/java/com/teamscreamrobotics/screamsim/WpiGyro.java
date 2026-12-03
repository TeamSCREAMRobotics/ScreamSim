package com.teamscreamrobotics.screamsim;

import edu.wpi.first.hal.SimDouble;
import edu.wpi.first.wpilibj.simulation.SimDeviceSim;

/**
 * Gyros that show up as WPILib simulated devices: a navX, or the ADXRS450 on the roboRIO's SPI
 * port. Both count clockwise as positive, in degrees; the simulator sends counter-clockwise radians.
 */
final class WpiGyro implements SimBridge.Device {
  private final String kind;
  private final String key;
  private final int index;
  private SimDouble yaw;
  private SimDouble rate;
  private SimDouble pitch;
  private SimDouble roll;
  private int tries;

  WpiGyro(String kind, String key, int index) {
    this.kind = kind;
    this.key = key;
    this.index = index;
  }

  /** The robot's gyro object may not exist yet when the simulator connects, so keep looking. */
  private void find() {
    if (tries++ % 250 != 0) return;
    if (kind.equals("navx")) {
      var names = SimDeviceSim.enumerateDevices("navX-Sensor");
      if (names.length == 0) return;
      SimDeviceSim device = new SimDeviceSim(names[Math.min(index, names.length - 1)].name);
      yaw = device.getDouble("Yaw");
      rate = device.getDouble("Rate");
      pitch = device.getDouble("Pitch");
      roll = device.getDouble("Roll");
    } else {
      SimDeviceSim device = new SimDeviceSim("Gyro:ADXRS450", index);
      yaw = device.getDouble("angle_x");
      rate = device.getDouble("rate_x");
    }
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
    if (yaw == null) find();
    if (yaw == null) return;
    yaw.set(-Math.toDegrees(in[at]));
    if (rate != null) rate.set(-Math.toDegrees(in[at + 5]));
    if (pitch != null) pitch.set(Math.toDegrees(in[at + 1]));
    if (roll != null) roll.set(Math.toDegrees(in[at + 2]));
  }

  public boolean refreshConfig() {
    return true;
  }

  public boolean ready() {
    return true;
  }
}