package com.teamscreamrobotics.screamsim;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Quaternion;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.networktables.DoubleArrayPublisher;
import edu.wpi.first.networktables.DoubleArraySubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StringArrayPublisher;
import edu.wpi.first.networktables.StringArraySubscriber;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.networktables.StringSubscriber;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj.simulation.DIOSim;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Consumer;

/**
 * Connects a WPILib desktop simulation to the ScreamSim app over NetworkTables.
 *
 * <p>Call {@link #start()} once, after the robot's hardware objects exist. The simulator publishes
 * the list of devices it models; the bridge binds each by CAN ID, sends every motor's applied
 * voltage out and writes rotor, encoder and gyro state back. Nothing happens on a real robot.
 *
 * <p>Wire layout (keep in step with DeviceLayout in ScreamSim.Core): a frame is a 4-value header
 * followed by each device's slots in list order.
 */
public final class SimBridge {
  /** Protocol version, checked by the simulator. */
  public static final int PROTOCOL_VERSION = 1;

  private static final String ROOT = "/ScreamSim/";
  private static final int HEADER = 4;
  private static final double PERIOD = 0.004;
  private static final double CONNECT_TIMEOUT = 0.25;
  private static final double SEED_DELAY = 0.3;
  private static final int JOYSTICKS = 2;

  private static volatile SimBridge instance;

  /** Start the bridge. Safe to call more than once; does nothing outside simulation. */
  public static synchronized void start() {
    start(null);
  }

  /**
   * Start the bridge and let the simulator set the robot's odometry. The simulator places the
   * robot somewhere real on the field, while odometry boots at the origin; without this the two
   * disagree until an autonomous routine resets the pose.
   *
   * <p>Typical use: {@code SimBridge.start(drivetrain::resetPose)}.
   *
   * @param poseSeeder called with the simulator's true pose when it connects and whenever the
   *     robot is reset or repositioned in the simulator; null to leave odometry alone
   */
  public static synchronized void start(Consumer<Pose2d> poseSeeder) {
    if (instance != null || !RobotBase.isSimulation()) return;
    instance = new SimBridge(NetworkTableInstance.getDefault(), poseSeeder);
  }

  /**
   * Hand the bridge the robot's REV SPARK MAX and SPARK Flex objects. REVLib allows only one
   * object per CAN ID, so unlike CTRE devices the bridge cannot make its own; call this once with
   * every SPARK the simulator models. Does nothing outside simulation.
   *
   * <p>Typical use: {@code SimBridge.register(leftLeader, leftFollower, rightLeader, rightFollower);}
   */
  public static void register(Object... sparks) {
    if (!RobotBase.isSimulation()) return;
    for (Object spark : sparks) RevDevices.register(spark);
    SimBridge b = instance;
    if (b != null) b.boundList = new String[0];   // bind again, now that they are known
  }

  /** True while the simulator is sending state. Use it to stand down any built-in simulation. */
  public static boolean isConnected() {
    SimBridge b = instance;
    return b != null && b.connected;
  }

  /** Ground-truth robot pose on the field from the simulator, or the origin when not connected. */
  public static Pose3d getTruePose() {
    SimBridge b = instance;
    if (b == null) return new Pose3d();
    double[] p = b.poseSub.get();
    if (p.length != 7) return new Pose3d();
    return new Pose3d(p[0], p[1], p[2], new Rotation3d(new Quaternion(p[3], p[4], p[5], p[6])));
  }

  // ---------------------------------------------------------------------------------------------

  /** Cameras simulated on the robot side from the simulator's true pose. */
  interface VisionAdapter {
    void update(Pose3d truePose);
  }

  interface Device {
    String key();

    int outSlots();

    int inSlots();

    void read(double[] out, int at);

    void write(double[] in, int at, double batteryVolts);

    /**
     * Re-read the settings that change how sim state maps to what robot code sees. Blocks on a
     * config round trip, so it is only ever called from the config thread.
     *
     * @return true when the settings were read
     */
    boolean refreshConfig();

    /** False until the first successful config read; state is not exchanged before then. */
    boolean ready();

    /** For a motor controller: its stator current limit in amps, 0 for none. Negative for anything else. */
    default double statorLimit() {
      return -1;
    }
  }

  /** A roboRIO digital input: a beam break or a limit switch. */
  static final class Digital implements Device {
    private final String key;
    private final DIOSim sim;

    Digital(String key, int channel) {
      this.key = key;
      sim = new DIOSim(channel);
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
      sim.setValue(in[at] != 0);
    }

    public boolean refreshConfig() {
      return true;
    }

    public boolean ready() {
      return true;
    }
  }

  // ---------------------------------------------------------------------------------------------

  private final NetworkTableInstance nt;
  private final StringArraySubscriber devicesSub;
  private final StringSubscriber busSub;
  private final DoubleArraySubscriber inSub;
  private final DoubleArraySubscriber poseSub;
  private final DoubleArraySubscriber controlSub;
  private final DoubleArraySubscriber[] joystickSubs = new DoubleArraySubscriber[JOYSTICKS];
  private final StringArrayPublisher layoutPub;
  private final DoubleArrayPublisher outPub;
  private final StringPublisher statusPub;
  private final DoubleArrayPublisher limitsPub;
  private final StringArraySubscriber photonSub;
  private final DoubleArraySubscriber tagsSub;
  private String[] photonBound = new String[0];
  private VisionAdapter vision;
  private double[] lastLimits = new double[0];
  private final Notifier notifier;

  private volatile List<Device> devices = List.of();
  private String[] boundList = new String[0];
  private String boundBus = "";
  private double[] out = new double[HEADER];
  private int inSize = HEADER;
  private long seq;
  private double lastInSeq = -1;
  private double lastInTime = Double.NEGATIVE_INFINITY;
  private volatile boolean connected;
  private volatile boolean allReady;
  private int tick;
  private int dsMismatch;
  private boolean dsConflict;
  private boolean lastCommandedEnable;
  private boolean managingDs;
  private String lastStatus = "";
  private String missing = "";
  private final Consumer<Pose2d> poseSeeder;
  private double lastSeed = Double.NaN;
  private double connectedSince = Double.POSITIVE_INFINITY;

  private SimBridge(NetworkTableInstance nt, Consumer<Pose2d> poseSeeder) {
    this.nt = nt;
    this.poseSeeder = poseSeeder;
    devicesSub = nt.getStringArrayTopic(ROOT + "devices").subscribe(new String[0]);
    busSub = nt.getStringTopic(ROOT + "canBus").subscribe("");
    inSub = nt.getDoubleArrayTopic(ROOT + "in").subscribe(new double[0], PubSubOption.periodic(PERIOD));
    poseSub = nt.getDoubleArrayTopic(ROOT + "truePose").subscribe(new double[0]);
    controlSub = nt.getDoubleArrayTopic(ROOT + "control").subscribe(new double[0]);
    for (int i = 0; i < JOYSTICKS; i++) {
      joystickSubs[i] = nt.getDoubleArrayTopic(ROOT + "joystick/" + i).subscribe(new double[0]);
    }
    layoutPub = nt.getStringArrayTopic(ROOT + "layout").publish();
    outPub =
        nt.getDoubleArrayTopic(ROOT + "out")
            .publish(PubSubOption.periodic(PERIOD), PubSubOption.sendAll(true));
    statusPub = nt.getStringTopic(ROOT + "status").publish();
    limitsPub = nt.getDoubleArrayTopic(ROOT + "statorLimits").publish();
    photonSub = nt.getStringArrayTopic(ROOT + "photonCameras").subscribe(new String[0]);
    tagsSub = nt.getDoubleArrayTopic(ROOT + "tags").subscribe(new double[0]);
    statusPub.set("bridge v" + PROTOCOL_VERSION + " waiting for simulator");

    notifier = new Notifier(this::update);
    notifier.setName("ScreamSimBridge");
    notifier.startPeriodic(PERIOD);

    Thread config = new Thread(this::configLoop, "ScreamSimBridgeConfig");
    config.setDaemon(true);
    config.start();
  }

  /**
   * Motor inverts and encoder offsets are read once for every device right after binding, then
   * re-read slowly, one device every two seconds, in case robot code changes them later. Each
   * read is a config round trip on the simulated bus; doing them all at once every second starved
   * the status signals and produced "CAN message is stale" warnings.
   */
  private void configLoop() {
    int next = 0;
    long lastSlow = System.nanoTime();
    while (true) {
      try {
        Thread.sleep(50);
      } catch (InterruptedException e) {
        return;
      }
      List<Device> devs = devices;
      boolean all = true;
      for (Device d : devs) {
        if (!d.ready() && !d.refreshConfig()) all = false;
      }
      allReady = all && !devs.isEmpty();
      if (all && !devs.isEmpty() && System.nanoTime() - lastSlow > 2_000_000_000L) {
        lastSlow = System.nanoTime();
        devs.get(next++ % devs.size()).refreshConfig();
      }
    }
  }

  private void bind(String[] list, String bus) {
    missing = "";
    List<Device> made = new ArrayList<>();
    int outSize = HEADER;
    int in = HEADER;
    for (String key : list) {
      int slash = key.indexOf('/');
      if (slash < 0) continue;
      int id;
      try {
        id = Integer.parseInt(key.substring(slash + 1));
      } catch (NumberFormatException e) {
        continue;
      }
      String kind = key.substring(0, slash);
      Device d = null;
      // Each vendor's devices live in a class of their own, loaded only when the simulator asks
      // for one, so a robot project needs only the vendor libraries it actually uses.
      try {
        switch (kind) {
          case "talonfx":
          case "cancoder":
          case "pigeon2":
          case "canrange":
            d = PhoenixDevices.create(kind, key, id, bus);
            break;
          case "sparkmax":
          case "sparkflex":
            d = RevDevices.create(key, id);
            if (d == null) missing += " " + key;
            break;
          case "navx":
          case "adxrs450":
            d = new WpiGyro(kind, key, id);
            break;
          case "dio":
            d = new Digital(key, id);
            break;
          default:
            break;
        }
      } catch (LinkageError e) {
        DriverStation.reportWarning(
            "ScreamSim: the simulator has a " + kind + " but its vendor library is not in this robot project: " + e, false);
      }
      if (d == null) {
        DriverStation.reportWarning("ScreamSim: cannot simulate '" + key + "'", false);
        continue;
      }
      made.add(d);
      outSize += d.outSlots();
      in += d.inSlots();
    }
    allReady = false;
    devices = List.copyOf(made);
    boundList = list;
    boundBus = bus;
    out = new double[outSize];
    inSize = in;
    layoutPub.set(made.stream().map(Device::key).toArray(String[]::new));
  }

  private void status() {
    String s =
        "bridge v" + PROTOCOL_VERSION + " " + devices.size() + " devices"
            + (allReady ? "" : " (reading device configs)")
            + (missing.isEmpty() ? "" : " NOT REGISTERED:" + missing + " (call SimBridge.register(...) with each SPARK)")
            + (dsConflict ? " DS-CONFLICT" : "");
    if (!s.equals(lastStatus)) {
      lastStatus = s;
      statusPub.set(s);
    }
    // Stator limits per motor controller, in layout order, so the simulator can cap current the same way.
    if (allReady) {
      double[] limits = devices.stream().mapToDouble(Device::statorLimit).filter(a -> a >= 0).toArray();
      if (!Arrays.equals(limits, lastLimits)) {
        lastLimits = limits;
        limitsPub.set(limits);
      }
    }
  }

  private void update() {
    String[] wanted = devicesSub.get();
    String bus = busSub.get();
    if (!Arrays.equals(wanted, boundList) || !bus.equals(boundBus)) bind(wanted, bus);
    List<Device> devs = devices;
    status();
    if (devs.isEmpty() || !allReady) {
      connected = false;
      return;
    }
    double now = Timer.getFPGATimestamp();

    // Newest state from the simulator.
    double[] in = inSub.get();
    if (in.length == inSize && in[0] != lastInSeq) {
      lastInSeq = in[0];
      lastInTime = now;
      double battery = in[3];
      int at = HEADER;
      for (Device d : devs) {
        d.write(in, at, battery);
        at += d.inSlots();
      }
    }
    boolean wasConnected = connected;
    connected = now - lastInTime < CONNECT_TIMEOUT;
    if (connected && !wasConnected) connectedSince = now;

    // control[5] is a counter the simulator changes whenever odometry should jump to the true pose.
    // Wait a moment after the simulator takes over: its wheel positions replace the built-in
    // simulation's, and odometry reads that jump as travel. Seeding before it has passed is undone.
    if (connected && poseSeeder != null && now - connectedSince > SEED_DELAY) {
      double[] c = controlSub.get();
      double[] p = poseSub.get();
      if (c.length >= 6 && p.length == 7 && c[5] != lastSeed) {
        lastSeed = c[5];
        poseSeeder.accept(
            new Pose3d(p[0], p[1], p[2], new Rotation3d(new Quaternion(p[3], p[4], p[5], p[6])))
                .toPose2d());
      }
    }

    // Applied voltages back to the simulator.
    out[0] = ++seq;
    out[1] = now;
    out[2] = lastInSeq;
    out[3] = DriverStation.isEnabled() ? 1 : 0;
    int at = HEADER;
    for (Device d : devs) {
      d.read(out, at);
      at += d.outSlots();
    }
    outPub.set(out);

    if (++tick % 5 == 0) {
      driverStation();
      vision();
    }
    nt.flush();
  }

  /**
   * PhotonVision cameras the simulator lists are simulated here, by PhotonVision's own simulation,
   * from the true pose. Needs photonlib in the robot project; without it, says so once.
   */
  private void vision() {
    String[] cameras = photonSub.get();
    double[] tags = tagsSub.get();
    if (!Arrays.equals(cameras, photonBound) && tags.length > 2) {
      photonBound = cameras;
      vision = null;
      if (cameras.length > 0) {
        try {
          vision = new PhotonAdapter(cameras, tags);
        } catch (LinkageError | RuntimeException e) {
          DriverStation.reportWarning(
              "ScreamSim: PhotonVision cameras are set up in the simulator, but they could not be"
                  + " started in this robot project (is photonlib a vendordep?): " + e,
              false);
        }
      }
    }
    if (vision != null && connected) {
      try {
        vision.update(getTruePose());
      } catch (RuntimeException e) {
        DriverStation.reportWarning("ScreamSim: PhotonVision simulation stopped: " + e, false);
        vision = null;
      }
    }
  }

  /**
   * control = [manage, enabled, mode (0 teleop, 1 auto, 2 test), alliance (0 blue, 1 red), match
   * time, pose-seed counter]. Only when manage is 1 does the simulator own the driver station; otherwise the WPILib
   * sim GUI or a real Driver Station stays in charge.
   */
  private void driverStation() {
    double[] c = controlSub.get();
    if (!connected || c.length < 5 || c[0] == 0) {
      dsMismatch = 0;
      dsConflict = false;
      // If the simulator was acting as driver station and has gone away or handed back, do not
      // leave the robot enabled with the last stick positions frozen in place.
      if (managingDs) {
        managingDs = false;
        DriverStationSim.setEnabled(false);
        for (int i = 0; i < JOYSTICKS; i++) {
          DriverStationSim.setJoystickButtons(i, 0);
          for (int a = 0; a < 6; a++) DriverStationSim.setJoystickAxis(i, a, 0);
        }
        DriverStationSim.notifyNewData();
      }
      return;
    }
    managingDs = true;
    // Something else (the WPILib sim GUI's driver station) may be writing the same state. If what
    // we commanded 20 ms ago keeps getting undone, say so instead of fighting silently.
    if (lastCommandedEnable && !DriverStation.isEnabled()) dsMismatch = Math.min(dsMismatch + 5, 100);
    else dsMismatch = Math.max(dsMismatch - 1, 0);
    dsConflict = dsMismatch > 40;
    lastCommandedEnable = c[1] != 0;
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setEnabled(c[1] != 0);
    DriverStationSim.setAutonomous(c[2] == 1);
    DriverStationSim.setTest(c[2] == 2);
    DriverStationSim.setAllianceStationId(c[3] == 1 ? AllianceStationID.Red1 : AllianceStationID.Blue1);
    DriverStationSim.setMatchTime(c[4]);

    // joystick/N = [button bitmask, POV degrees or -1, axis 0, axis 1, ...]
    for (int i = 0; i < JOYSTICKS; i++) {
      double[] j = joystickSubs[i].get();
      if (j.length < 2) continue;
      DriverStationSim.setJoystickIsXbox(i, true);
      DriverStationSim.setJoystickButtonCount(i, 16);
      DriverStationSim.setJoystickButtons(i, (int) j[0]);
      DriverStationSim.setJoystickPOVCount(i, 1);
      DriverStationSim.setJoystickPOV(i, 0, (int) j[1]);
      DriverStationSim.setJoystickAxisCount(i, j.length - 2);
      for (int a = 2; a < j.length; a++) DriverStationSim.setJoystickAxis(i, a - 2, j[a]);
    }
    DriverStationSim.notifyNewData();
  }
}
