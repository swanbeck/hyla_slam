"""Starts the hyla_slam node (and the behaviour tree), plays scans to it and records poses and memory."""
import array
import os
import signal
import subprocess
import tempfile
import threading
import time

import numpy as np
import rclpy
from builtin_interfaces.msg import Time
from geometry_msgs.msg import PoseStamped, TransformStamped
from hyla_slam_interfaces.srv import GetDisplacement, GetMap, GetPose, IndexData, LookupHashes, ManageLocalStorage, SetPose
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Empty
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

HERE = os.path.dirname(os.path.abspath(__file__))
NODE = "/ws/install/hyla_slam/lib/hyla_slam/behaviors_node"
RUNNER = "/ws/install/hyla_replication/lib/hyla_replication/bt_runner"
PLUGIN = "/ws/install/hyla_slam_behaviors/lib/libhyla_slam_behaviors.so"
SENSOR = "os_sensor"
SERVICES = {"get_mapping_displacement": GetDisplacement, "get_map": GetMap, "get_pose": GetPose, "index_data": IndexData, "lookup_hashes": LookupHashes,
            "manage_local_storage": ManageLocalStorage, "set_localization_estimate": SetPose,
            "enable_localization": Trigger, "disable_localization": Trigger, "unload_data": Trigger,
            "load_data": Trigger, "update_localization_map": Trigger}


def rss_mb(pid):
    """Resident memory of a process in MB, or None after its end."""
    try:
        with open(f"/proc/{pid}/statm", encoding="ascii") as stream:
            return int(stream.read().split()[1]) * os.sysconf("SC_PAGE_SIZE") / 1e6
    except (OSError, IndexError):
        return None


def to_stamp(seconds):
    nanoseconds = int(round((1000.0 + seconds) * 1e9))
    return Time(sec=nanoseconds // 10**9, nanosec=nanoseconds % 10**9)


def to_cloud(points, stamp, frame=SENSOR):
    points = np.ascontiguousarray(points, np.float32)
    msg = PointCloud2(height=1, width=len(points), is_dense=True, point_step=16, row_step=16 * len(points))
    msg.header.frame_id = frame
    msg.header.stamp = stamp
    msg.fields = [PointField(name=name, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                  for i, name in enumerate(("x", "y", "z", "intensity"))]
    msg.data = array.array("B", points.tobytes())
    return msg


def from_cloud(msg):
    offsets = {field.name: field.offset for field in msg.fields}
    layout = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                       "offsets": [offsets[n] for n in "xyz"], "itemsize": msg.point_step})
    points = np.frombuffer(bytes(msg.data), layout)
    return np.stack([points[n] for n in "xyz"], axis=1)


def quaternion(rotation):
    """x, y, z, w"""
    w, v = np.linalg.eigh(np.array([
        [rotation[0, 0] - rotation[1, 1] - rotation[2, 2], 0, 0, 0],
        [rotation[0, 1] + rotation[1, 0], rotation[1, 1] - rotation[0, 0] - rotation[2, 2], 0, 0],
        [rotation[0, 2] + rotation[2, 0], rotation[1, 2] + rotation[2, 1],
         rotation[2, 2] - rotation[0, 0] - rotation[1, 1], 0],
        [rotation[2, 1] - rotation[1, 2], rotation[0, 2] - rotation[2, 0], rotation[1, 0] - rotation[0, 1],
         np.trace(rotation)]]) / 3.0)
    return v[:, np.argmax(w)]


def rotation_of(q):
    x, y, z, w = np.array([q.x, q.y, q.z, q.w]) / np.linalg.norm([q.x, q.y, q.z, q.w])
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def to_transform(pose, parent, child, stamp=None):
    msg = TransformStamped()
    msg.header.frame_id, msg.child_frame_id = parent, child
    msg.header.stamp = stamp or Time()
    move, turn = msg.transform.translation, msg.transform.rotation
    move.x, move.y, move.z = (float(v) for v in pose[:3, 3])
    turn.x, turn.y, turn.z, turn.w = (float(v) for v in quaternion(pose[:3, :3]))
    return msg


def to_pose(pose, frame):
    msg = PoseStamped()
    msg.header.frame_id = frame
    msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = (float(v) for v in pose[:3, 3])
    turn = msg.pose.orientation
    turn.x, turn.y, turn.z, turn.w = (float(v) for v in quaternion(pose[:3, :3]))
    return msg


class Session:
    """One run of the hyla_slam node with its map in `folder`."""

    def __init__(self, folder, overrides=None, robot_frame=SENSOR, robot_to_sensor=None):
        os.makedirs(folder, exist_ok=True)
        self.folder, self.robot_frame = folder, robot_frame
        self.log = open(os.path.join(folder, "node.log"), "a", encoding="utf-8")
        self.poses, self.arrived = {}, threading.Condition()
        command = [NODE, "--ros-args", "--params-file", os.path.join(HERE, "params.yaml"),
                   "-p", f"mapping.data_dir:={folder}", "-p", f"robot_frame:={robot_frame}"]
        for key, value in (overrides or {}).items():
            command += ["-p", f"{key}:={value}"]
        self.process = subprocess.Popen(command, stdout=self.log, stderr=subprocess.STDOUT)
        self.tree = None

        self.node = rclpy.create_node("hyla_player")
        self.cloud_pub = self.node.create_publisher(PointCloud2, "/ouster/points", QoSProfile(depth=5))
        self.tf_pub = self.node.create_publisher(TFMessage, "/tf", QoSProfile(depth=100))
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.stop_pub = self.node.create_publisher(Empty, "/stop_slam", latched)
        self.static_pub = self.node.create_publisher(TFMessage, "/tf_static", latched)
        self.node.create_subscription(TFMessage, "/tf", self.on_tf, QoSProfile(depth=100))
        self.handles = {name: self.node.create_client(kind, f"/hyla_slam/{name}") for name, kind in SERVICES.items()}
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()
        # as in a recorded robot, a static transform makes the sensor frame known before the first pose
        if robot_frame == SENSOR:
            static = to_transform(np.eye(4), SENSOR, SENSOR + "_child")
        else:
            static = to_transform(np.eye(4) if robot_to_sensor is None else robot_to_sensor, robot_frame, SENSOR)
        self.static_pub.publish(TFMessage(transforms=[static]))
        if not self.handles["get_pose"].wait_for_service(timeout_sec=30.0):
            raise RuntimeError("the hyla_slam node did not start; see " + self.log.name)
        time.sleep(1.0)

    def on_tf(self, msg):
        with self.arrived:
            for item in msg.transforms:
                if item.header.frame_id == "map":
                    pose = np.eye(4)
                    move = item.transform.translation
                    pose[:3, :3], pose[:3, 3] = rotation_of(item.transform.rotation), (move.x, move.y, move.z)
                    self.poses[(item.header.stamp.sec, item.header.stamp.nanosec)] = pose
            self.arrived.notify_all()

    def call(self, name, timeout=600.0, **fields):
        """Calls a service of the node; None when there is no answer or the node has died."""
        future = self.handles[name].call_async(SERVICES[name].Request(**fields))
        limit = time.monotonic() + timeout
        while not future.done():
            if time.monotonic() > limit or self.process.poll() is not None:
                return None
            time.sleep(0.002)
        return future.result()

    def start_tree(self, keep_in_memory=False, start=None):
        """start: (latitude, longitude, height) of the first pose, or None for the identity."""
        with open(os.path.join(HERE, "bt.xml"), encoding="utf-8") as stream:
            text = stream.read()
        if keep_in_memory:
            text = text.replace('unload_data="true"', 'unload_data="false"')
        if start is not None:
            text = text.replace("<!--START_POSE-->", '<hyla_slam_GeodeticToEcef latitude="{}" longitude="{}" '
                                'height="{}" heading="0" frame="map" pose="{{start}}"/>'.format(*start))
            text = text.replace("<hyla_slam_SetLocalizationEstimate/>",
                                '<hyla_slam_SetLocalizationEstimate pose="{start}"/>')
        with tempfile.NamedTemporaryFile("w", suffix=".xml", delete=False) as stream:
            stream.write(text)
        self.tree_log = open(os.path.join(self.folder, "tree.log"), "a", encoding="utf-8")
        self.tree = subprocess.Popen([RUNNER, stream.name, PLUGIN], stdout=self.tree_log, stderr=subprocess.STDOUT)

    def wait_pose(self, key, timeout):
        with self.arrived:
            self.arrived.wait_for(lambda: key in self.poses, timeout)
            return self.poses.get(key)

    def play(self, source, count, period, progress=None):
        """Publishes each scan after the pose of the scan before has come, not faster than one scan per `period`."""
        rows, poses = [], []
        started = time.monotonic()
        for index in range(count):
            stamp_s, cloud = source.scan(index)
            msg = to_cloud(cloud, to_stamp(stamp_s))
            key = (msg.header.stamp.sec, msg.header.stamp.nanosec)
            due = started + index * period
            if index > 0 and time.monotonic() < due:
                time.sleep(due - time.monotonic())
            sent = time.monotonic()
            self.cloud_pub.publish(msg)
            pose = self.wait_pose(key, 0.5 if index == 0 else 3.0)
            tries = 0
            while index == 0 and pose is None and tries < 60:
                self.cloud_pub.publish(msg)  # localization is enabled by the tree: repeat the first scan until then
                pose = self.wait_pose(key, 0.5)
                tries += 1
            if index == 0:
                started = time.monotonic()
            now = time.monotonic()
            memory = rss_mb(self.process.pid)
            if self.process.poll() is not None or memory is None:
                break
            poses.append(np.full((4, 4), np.nan) if pose is None else pose)
            rows.append((index, now - started, now - sent, memory))
            with self.arrived:
                self.poses.clear()
            if progress and index % progress == 0:
                print(f"[demo]   scan {index}/{count}  {rows[-1][1]:.0f} s  RSS {memory:.0f} MB", flush=True)
        return np.array(rows), np.array(poses)

    def stop_tree(self, timeout=600):
        """Ends the tree (localization off, data in memory written to disk); True when it reports SUCCESS."""
        self.stop_pub.publish(Empty())
        try:
            code = self.tree.wait(timeout)
        except subprocess.TimeoutExpired:
            self.tree.kill()
            code = -1
        self.tree_log.close()
        return code == 0

    def index(self, points, pose, unload=True, stamp=0.0):
        """Adds a cloud at a known pose (map <- sensor) through the index_data service."""
        return self.call("index_data", lookup_transform=False, unload_data=unload, cloud=to_cloud(points, to_stamp(stamp)),
                         local_transform=to_transform(np.eye(4), SENSOR, SENSOR),
                         global_transform=to_transform(np.linalg.inv(pose), SENSOR, "map"))

    def close(self):
        if self.process.poll() is None:
            self.process.send_signal(signal.SIGINT)
            try:
                self.process.wait(300)
            except subprocess.TimeoutExpired:
                self.process.kill()
        self.executor.shutdown()
        self.thread.join(5)
        self.node.destroy_node()
        self.log.close()
        return self.process.returncode
