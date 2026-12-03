package com.teamscreamrobotics.screamsim;

import edu.wpi.first.apriltag.AprilTag;
import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Transform3d;
import edu.wpi.first.math.geometry.Translation3d;
import java.util.ArrayList;
import java.util.List;
import org.photonvision.PhotonCamera;
import org.photonvision.simulation.PhotonCameraSim;
import org.photonvision.simulation.SimCameraProperties;
import org.photonvision.simulation.VisionSystemSim;

/**
 * PhotonVision cameras, simulated with PhotonVision's own camera simulation and fed the
 * simulator's true robot pose. Robot code reads its {@code PhotonCamera}s as it does on the robot.
 *
 * <p>Kept in a class of its own so that a robot project without photonlib never loads it.
 */
final class PhotonAdapter implements SimBridge.VisionAdapter {
  private final VisionSystemSim sim = new VisionSystemSim("ScreamSim");

  /**
   * @param cameras one entry per camera: name; x; y; z (m, robot frame); roll; pitch up; yaw (deg);
   *     width; height (px); diagonal field of view (deg); frames per second; latency (ms)
   * @param tags field length, field width, then for each tag: id, x, y, z, and the direction its
   *     face points (x, y, z)
   */
  PhotonAdapter(String[] cameras, double[] tags) {
    List<AprilTag> list = new ArrayList<>();
    for (int i = 2; i + 6 < tags.length; i += 7) {
      double yaw = Math.atan2(tags[i + 5], tags[i + 4]);
      double pitch = -Math.asin(Math.max(-1, Math.min(1, tags[i + 6])));
      list.add(
          new AprilTag(
              (int) tags[i],
              new Pose3d(tags[i + 1], tags[i + 2], tags[i + 3], new Rotation3d(0, pitch, yaw))));
    }
    sim.addAprilTags(new AprilTagFieldLayout(list, tags[0], tags[1]));

    for (String entry : cameras) {
      String[] p = entry.split(";");
      if (p.length < 12) continue;
      double[] v = new double[p.length];
      for (int i = 1; i < p.length; i++) v[i] = Double.parseDouble(p[i]);
      SimCameraProperties props = new SimCameraProperties();
      props.setCalibration((int) v[7], (int) v[8], Rotation2d.fromDegrees(v[9]));
      props.setCalibError(0.25, 0.08);
      props.setFPS(v[10]);
      props.setAvgLatencyMs(v[11]);
      props.setLatencyStdDevMs(5);
      PhotonCameraSim camera = new PhotonCameraSim(new PhotonCamera(p[0]), props);
      // No pictures: nothing looks at them, and drawing them costs more than the rest together.
      camera.enableRawStream(false);
      camera.enableProcessedStream(false);
      camera.enableDrawWireframe(false);
      // WPILib's pitch is positive nose-down; the simulator gives upward tilt.
      sim.addCamera(
          camera,
          new Transform3d(
              new Translation3d(v[1], v[2], v[3]),
              new Rotation3d(Math.toRadians(v[4]), -Math.toRadians(v[5]), Math.toRadians(v[6]))));
    }
  }

  @Override
  public void update(Pose3d truePose) {
    sim.update(truePose);
  }
}