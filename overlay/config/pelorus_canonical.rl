# Pelorus configuration for the benchmark's canonical bag (see
# benchmark-HDMapping-Orchestration README, "Canonical bag"), Ratslang format.
# The same as pelorus_bunker.rl with only the sensor description changed: the
# canonical topics, the identity lidar->IMU transform, and no Bunker-specific
# map resolution. Every other option keeps the author's default (see
# `pelorus config generate full`). The run script adds the output paths on the
# command line.

lidar {
  # /lidar/pointcloud: x, y, z, intensity (float32), ring (uint16), `time`
  # (float32, seconds after the header stamp, which is the first point) and
  # `t` (uint32 ns). Pelorus' Velodyne layout reads `time` for deskewing.
  topic = "/lidar/pointcloud"
  vendor = Velodyne
}

# Minimum point range 0.5 m, as the canonical configs of the other algorithms
# (removes the rig and operator). The default 4m.. is meant for "the robot
# itself" on the author's platforms.
preprocessing.filter.distance.range = 0.5m..
parallelism.num_threads = 4

imu {
  # Rotated into the lidar frame, in m/s^2 (Pelorus scales every sample by
  # 9.81 / mean static acceleration anyway).
  topic = "/lidar/imu"

  from_lidar_transform {
    # The canonical IMU is in the lidar frame. The default belongs to an Ouster sensor.
    translation = [0.0mm, 0.0mm, 0.0mm]
    rotation = [ [1.0, 0.0, 0.0],
                 [0.0, 1.0, 0.0],
                 [0.0, 0.0, 1.0] ]
  }
}
