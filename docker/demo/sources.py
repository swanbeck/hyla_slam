"""LiDAR sequences: each source yields (time [s], Nx4 float32 cloud) and may give ground-truth sensor poses."""
import glob
import os

import numpy as np


def matrix(rotation, translation):
    out = np.eye(4)
    out[:3, :3] = rotation
    out[:3, 3] = translation
    return out


def yaw_matrix(yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


class Kitti:
    """KITTI odometry layout: sequences/<seq>/velodyne/*.bin, calib.txt, times.txt and poses/<seq>.txt."""

    def __init__(self, root, sequence="00"):
        base = os.path.join(root, "sequences", sequence)
        self.files = sorted(glob.glob(os.path.join(base, "velodyne", "*.bin")))
        self.times = np.loadtxt(os.path.join(base, "times.txt"))[:len(self.files)]
        self.truth = None
        pose_file = os.path.join(root, "poses", sequence + ".txt")
        if os.path.exists(pose_file):
            with open(os.path.join(base, "calib.txt"), encoding="ascii") as stream:
                line = [row for row in stream if row.startswith("Tr")][0]
            velo_to_cam = np.vstack([np.array(line.split()[1:], float).reshape(3, 4), [0, 0, 0, 1]])
            cam = np.loadtxt(pose_file).reshape(-1, 3, 4)
            cam = np.concatenate([cam, np.tile([[[0, 0, 0, 1.0]]], (len(cam), 1, 1))], axis=1)
            self.truth = np.linalg.inv(velo_to_cam) @ cam @ velo_to_cam

    def __len__(self):
        return len(self.files)

    def scan(self, index):
        return float(self.times[index]), np.fromfile(self.files[index], np.float32).reshape(-1, 4)


class Nclt:
    """NCLT: <date>/velodyne_sync/*.bin and ground_truth/groundtruth_<date>.csv (positions of the robot body)."""

    def __init__(self, root, date="2012-01-08"):
        self.files = sorted(glob.glob(os.path.join(root, date, "velodyne_sync", "*.bin")))
        stamps = np.array([int(os.path.basename(name)[:-4]) for name in self.files])
        self.times = (stamps - stamps[0]) * 1e-6
        table = np.genfromtxt(os.path.join(root, "ground_truth", f"groundtruth_{date}.csv"), delimiter=",")
        table = table[np.isfinite(table[:, 1])]
        self.truth = np.tile(np.eye(4), (len(stamps), 1, 1))
        for axis in range(3):
            self.truth[:, axis, 3] = np.interp(stamps, table[:, 0], table[:, axis + 1])

    def __len__(self):
        return len(self.files)

    def scan(self, index):
        raw = np.fromfile(self.files[index], np.dtype([("p", "<u2", 3), ("i", "u1"), ("l", "u1")]))
        cloud = np.empty((len(raw), 4), np.float32)
        cloud[:, :3] = raw["p"] * 0.005 - 100.0
        cloud[:, 3] = raw["i"]
        # the Velodyne of the Segway is mounted with z down: x forward, z up here
        cloud[:, 1:3] *= -1.0
        return float(self.times[index]), cloud


class Bag:
    """ROS 2 bag with a PointCloud2 topic, read in order."""

    def __init__(self, path, topic):
        import rosbag2_py
        self.path, self.topic, self.truth = path, topic, None
        info = rosbag2_py.Info().read_metadata(path, "sqlite3")
        self.count = [t.message_count for t in info.topics_with_message_count if t.topic_metadata.name == topic][0]
        self.reader, self.next, self.start = None, 0, None

    def __len__(self):
        return self.count

    def scan(self, index):
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from sensor_msgs.msg import PointCloud2
        if self.reader is None or index < self.next:
            self.reader = rosbag2_py.SequentialReader()
            self.reader.open(rosbag2_py.StorageOptions(uri=self.path, storage_id="sqlite3"),
                             rosbag2_py.ConverterOptions("cdr", "cdr"))
            self.reader.set_filter(rosbag2_py.StorageFilter(topics=[self.topic]))
            self.next = 0
        data = None
        while self.next <= index:
            data = self.reader.read_next()[1]
            self.next += 1
        msg = deserialize_message(data, PointCloud2)
        offsets = {field.name: field.offset for field in msg.fields}
        names = ["x", "y", "z", "intensity"]
        kind = np.dtype({"names": names, "formats": ["<f4"] * 4, "offsets": [offsets[n] for n in names],
                         "itemsize": msg.point_step})
        points = np.frombuffer(bytes(msg.data), kind)
        cloud = np.stack([points[n] for n in names], axis=1)
        stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
        if self.start is None:
            self.start = stamp
        return stamp - self.start, cloud


class Simulated:
    """SIMULATED street: a car drives 400 m around a 200 m x 120 m block between uneven facades, 5 m/s, 10 Hz.

    Now and then the localization slips by some metres in this drive (see docker/REPLICATION_LOG.md, step 8).
    """

    def __init__(self, length=400.0, speed=5.0):
        rng = np.random.default_rng(7)
        self.size = np.array([200.0, 120.0])
        parts = []
        for scale, sign in ((1.0, 1.0), (1.0, -1.0)):
            for edge in range(4):
                along = np.arange(-15.0, self.size[edge % 2] + 15.0, 6.0)
                for start in along:
                    count = 6 * 8 * 30
                    depth = 10.0 + rng.uniform(0.0, 4.0)
                    u = start + rng.uniform(0, 6, count) * scale
                    wall = np.stack([u, np.full(count, sign * depth), rng.uniform(-1.7, 6.3, count)], axis=1)
                    side = np.stack([np.full(300, start), sign * rng.uniform(depth, 14.0, 300),
                                     rng.uniform(-1.7, 6.3, 300)], axis=1)
                    parts.append(self.place(np.vstack([wall, side]), edge))
        ground = rng.uniform([-40, -40], [self.size[0] + 40, self.size[1] + 40], (300000, 2))
        parts.append(np.column_stack([ground, np.full(len(ground), -1.7)]))
        self.world = np.vstack(parts)
        self.rng = rng
        distance = np.arange(0.0, length, speed / 10.0)
        self.times = np.arange(len(distance)) * 0.1
        self.truth = np.stack([self.pose(d) for d in distance])

    def corners(self):
        w, h = self.size
        return np.array([[0, 0], [w, 0], [w, h], [0, h]], float)

    def place(self, points, edge):
        rotation = yaw_matrix(edge * np.pi / 2)
        out = points @ rotation.T
        out[:, :2] += self.corners()[edge]
        return out

    def pose(self, distance):
        lengths = [self.size[0], self.size[1]] * 2
        distance = distance % sum(lengths)
        edge = 0
        while distance >= lengths[edge]:
            distance -= lengths[edge]
            edge += 1
        direction = yaw_matrix(edge * np.pi / 2)
        # turn over the last and first 8 m around a corner
        yaw = edge * np.pi / 2
        if lengths[edge] - distance < 8.0:
            yaw += (8.0 - (lengths[edge] - distance)) / 16.0 * np.pi / 2
        elif distance < 8.0:
            yaw -= (8.0 - distance) / 16.0 * np.pi / 2
        position = direction @ np.array([distance, 0, 0])
        position[:2] += self.corners()[edge]
        return matrix(yaw_matrix(yaw), position)

    def __len__(self):
        return len(self.times)

    def scan(self, index):
        pose = self.truth[index]
        near = self.world[np.linalg.norm(self.world[:, :2] - pose[:2, 3], axis=1) < 50.0]
        local = (near - pose[:3, 3]) @ pose[:3, :3] + self.rng.normal(0, 0.02, near.shape)
        return float(self.times[index]), np.column_stack([local, np.ones(len(local))]).astype(np.float32)


def open_source(name, root):
    if name == "kitti":
        return Kitti(root)
    if name == "nclt":
        return Nclt(root)
    if name == "ntu":
        return Bag(root, "/os1_cloud_node1/points")
    return Simulated()
