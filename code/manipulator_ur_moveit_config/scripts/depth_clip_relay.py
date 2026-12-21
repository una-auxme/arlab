#!/usr/bin/env python3
"""Turn the gripper camera depth image into a range-limited point cloud for MoveIt's octomap.

The cloud is read by MoveIt's PointCloudOctomapUpdater (see config/sensor3D.yaml). Pixels beyond max_range are kept
and pulled in to max_range + far_margin, so MoveIt only uses them to clear the space in front of a far background.
Optionally, the cloud is reduced to one point per octomap voxel. Optional filters (set to 0 or "" to turn them off)
remove ghost voxels caused by the Mia hand in front of the camera; dropped pixels give neither a voxel nor a clearing ray.
Points near or below the floor of the robot (z < min_z in floor_frame) are treated like far pixels: the floor clears
the space in front of it but gives no voxels.

Launch with:
    `ros2 launch manipulator_ur_moveit_config depth_clip_relay.launch.py`

Maintainers:
    Christopher Müller <christopher.mueller@uni-a.de>
    Julian Schropp <julian-schropp@web.de>
    Marc Stumpp <marc.stumpp@uni-a.de>
"""

from collections import deque
import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener

# Supported depth encodings: numpy dtype + scale to metres (RealSense: 16UC1 mm, Gazebo: 32FC1 m)
DEPTH_ENCODINGS = {"16UC1": (np.uint16, 0.001), "32FC1": (np.float32, 1.0)}

class DepthClipRelay(Node):
    """ROS2 node that relays the gripper camera depth image as a filtered point cloud.

    Topic interface:
        Input:  /camera_gripper/depth/image_rect_raw, /camera_gripper/depth/camera_info
        Output: /camera_gripper/depth_clipped/points (PointCloud2, depth optical frame or frame_id)
                /camera_gripper/depth_clipped/image_rect_raw, camera_info (clipped image, debug only)

    Parameters (all changeable at runtime):
        max_range (float): Range limit in m, must equal max_range in sensor3D.yaml.
        far_margin (float): Far pixels are pulled in to max_range + far_margin in m.
        far_mode (str): "free" keeps far pixels for clearing, "zero" drops them.
        stride (int): Use every stride-th pixel in u and v; must be >= 1.
        frame_skip (int): Process every frame_skip-th camera frame; must be >= 1.
        dedup_resolution (float): Voxel size in m, must equal octomap_resolution; 0 = off.
        map_frame (str): Frame of the voxel grid, must equal octomap_frame.
        frame_id (str): Frame written into the headers of all outputs (and used for the TF lookups);
            "" = keep the frame of the input image.
        floor_frame (str): Robot frame whose z = 0 is the floor (ranger_base_link); "" = floor filter off.
        min_z (float): Points with z < min_z in floor_frame in m are treated as far points (see far_mode).
        near_clip (float): Drop pixels closer than this in m; 0 = off.
        min_valid (str): "m/n": use a pixel only if valid in >= m of the last n frames; "" = off.
        box_size (float): Box edge length in m of the density filter on hit points; 0 = off.
        box_min_points (float): Box filter: min. points per box at 1 m range (scaled with 1/r^2).
        box_nb_factor (float): Box filter: min. points in the 26 neighbour boxes, as multiple of that threshold.
    """

    def __init__(self):
        super().__init__("depth_clip_relay")
        for name, default in (
            ("max_range", 2.0),
            ("far_margin", 0.05),
            ("far_mode", "free"),
            ("stride", 2),
            ("frame_skip", 1),
            ("dedup_resolution", 0.0),
            ("map_frame", "world"),
            ("frame_id", ""),
            ("floor_frame", "ranger_base_link"),
            ("min_z", 0.03),
            ("near_clip", 0.35),
            ("min_valid", "6/8"),
            ("box_size", 0.06),
            ("box_min_points", 10.0),
            ("box_nb_factor", 6.0),
        ):
            self.declare_parameter(name, default)
        self.info, self.rays, self.ray_key, self.n = None, None, None, 0
        self.valid_hist, self.valid_key, self.valid_mn = None, None, None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        out_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_pts = self.create_publisher(PointCloud2, "/camera_gripper/depth_clipped/points", out_qos)
        self.pub_img = self.create_publisher(Image, "/camera_gripper/depth_clipped/image_rect_raw", out_qos)
        self.pub_info = self.create_publisher(CameraInfo, "/camera_gripper/depth_clipped/camera_info", out_qos)
        self.create_subscription(CameraInfo, "/camera_gripper/depth/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera_gripper/depth/image_rect_raw", self.on_image, qos_profile_sensor_data)

    def p(self, name):
        """Return the current value of parameter `name`."""
        return self.get_parameter(name).value

    def on_info(self, msg):
        """Scale the camera info to the strided image and cache the pixel rays.

        Args:
            msg (CameraInfo): Camera info of the input depth image; modified in place and cached as self.info.
        """
        s = int(self.p("stride"))
        msg.width, msg.height = -(-msg.width // s), -(-msg.height // s)  # = size of d[::s, ::s]
        k, p = list(msg.k), list(msg.p)
        for i in (0, 2, 4, 5):
            k[i] /= s  # fx, cx, fy, cy
        for i in (0, 2, 5, 6):
            p[i] /= s
        msg.k, msg.p = k, p
        key = (msg.width, msg.height, *map(float, k))
        if key != self.ray_key:  # (re)compute pixel rays when intrinsics change
            self.ray_key = key
            u, v = np.meshgrid(np.arange(msg.width), np.arange(msg.height))
            self.rays = np.dstack(((u - k[2]) / k[0], (v - k[5]) / k[4], np.ones(u.shape))).astype(np.float32)  # z = 1
        self.info = msg

    def valid_filter(self, z):
        """Set pixels to 0 that were valid in fewer than m of the last n frames (min_valid, in place).

        Args:
            z (np.ndarray): Strided depth image (H, W) in m, 0 = invalid; modified in place.
        """
        txt = str(self.p("min_valid")).strip()
        if txt != self.valid_key:  # parameter changed: parse, restart history
            self.valid_key, self.valid_mn, self.valid_hist = txt, None, None
            if txt:
                try:
                    m, n = (int(x) for x in txt.split("/"))
                    if not 1 <= m <= n:
                        raise ValueError("need 1 <= m <= n")
                    self.valid_mn = (m, n)
                    self.get_logger().info(f"min_valid: pixel used if valid in >= {m} of the last {n} frames")
                except ValueError as ex:
                    self.get_logger().error(f"min_valid ignored (format 'm/n', e.g. '6/8'): {ex}")
        if self.valid_mn is None:
            return
        m, n = self.valid_mn
        if self.valid_hist is None or self.valid_hist[0].shape != z.shape:
            self.valid_hist = deque(maxlen=n)
        self.valid_hist.append(z > 0)
        z[np.count_nonzero(np.stack(self.valid_hist), axis=0) < m] = 0  # during the first m-1 frames: all dropped

    def box_filter(self, P):
        """Return the keep mask of the box density filter.

        Args:
            P (np.ndarray): Hit points (N, 3) in the camera frame.

        Returns:
            np.ndarray: False = point in a sparse box with sparse neighbourhood.
        """
        box = float(self.p("box_size"))
        if box <= 0 or len(P) == 0:
            return np.ones(len(P), bool)
        k = np.floor(P / box).astype(np.int64) + (1 << 20)
        hsh = (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]
        u, inv, cnt = np.unique(hsh, return_inverse=True, return_counts=True)
        ck = np.stack([(u >> 42) & 0x1FFFFF, (u >> 21) & 0x1FFFFF, u & 0x1FFFFF], 1)
        r = np.linalg.norm((ck - (1 << 20) + 0.5) * box, axis=1)
        thr = np.maximum(float(self.p("box_min_points")) / np.maximum(r, 0.3) ** 2, 1.0)  # expected density ~ 1/r^2
        sparse = cnt < thr
        drop = np.zeros(len(u), bool)
        if sparse.any():
            sk, nb = ck[sparse], np.zeros(int(sparse.sum()))
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    for dz in (-1, 0, 1):
                        if dx or dy or dz:
                            qh = ((sk[:, 0] + dx) << 42) | ((sk[:, 1] + dy) << 21) | (sk[:, 2] + dz)
                            i = np.clip(np.searchsorted(u, qh), 0, len(u) - 1)
                            nb += np.where(u[i] == qh, cnt[i], 0)
            drop[sparse] = nb < float(self.p("box_nb_factor")) * thr[sparse]
        return ~drop[inv]

    def lookup(self, target, header):
        """Return the transform target <- header.frame_id as (rotation matrix, translation).

        Uses the image time if available, otherwise the latest TF; never blocks. A slightly older TF is fine for the
        uses here (voxel grouping, floor test).

        Args:
            target (str): Target frame of the transform.
            header (std_msgs.msg.Header): Header of the depth image; source frame and stamp.

        Returns:
            tuple | None: (rot (3, 3), t (3,)) as float32, None if the TF is missing.
        """
        tf, err = None, None
        for stamp in (Time.from_msg(header.stamp), Time()):
            try:
                tf = self.tf_buffer.lookup_transform(target, header.frame_id, stamp).transform
                break
            except Exception as ex:
                err = ex
        if tf is None:
            self.get_logger().warn(f"No TF {target} <- {header.frame_id}, skipping frame: {err}", throttle_duration_sec=5.0)
            return None
        x, y, z, w = tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w
        rot = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ],
            dtype=np.float32,
        )
        t = np.array([tf.translation.x, tf.translation.y, tf.translation.z], dtype=np.float32)
        return rot, t

    def floor_mask(self, pts, header):
        """Return the floor mask: True = point below min_z in floor_frame.

        Args:
            pts (np.ndarray): Points (..., 3) in the camera frame.
            header (std_msgs.msg.Header): Header of the depth image, used for the TF lookup.

        Returns:
            np.ndarray | None: Mask of shape pts.shape[:-1], None if the TF is missing.
        """
        tf = self.lookup(str(self.p("floor_frame")).strip(), header)
        if tf is None:
            return None
        rot, t = tf
        return pts @ rot[2] + t[2] < float(self.p("min_z"))  # z in floor_frame only

    def dedup(self, pts, far, res, header):
        """Keep one point per octomap voxel in map_frame, hit and far points separately.

        Args:
            pts (np.ndarray): Points (N, 3) in the camera frame.
            far (np.ndarray): Far flags (N,), True = clear-only point.
            res (float): Voxel size in m (dedup_resolution).
            header (std_msgs.msg.Header): Header of the depth image, used for the TF lookup.

        Returns:
            tuple | None: (points, far flags), None if the TF is missing.
        """
        # The TF only groups points into voxels (the points themselves are not moved).
        tf = self.lookup(self.p("map_frame"), header)
        if tf is None:
            return None
        rot, t = tf
        key = np.floor((pts @ rot.T + t) / res).astype(np.int64) + (1 << 19)  # octomap grid cell (20 bit / axis)
        vox = ((key[:, 0] << 20) | key[:, 1]) << 20 | key[:, 2]  # voxel id in map_frame
        _, idx = np.unique(vox << 1 | far, return_index=True)  # + hit/far flag
        return pts[idx], far[idx]

    def on_image(self, msg):
        """Filter one depth frame and publish the point cloud and the clipped image.

        Args:
            msg (Image): Depth image (16UC1, mm); other encodings are ignored.
        """
        self.n += 1
        if self.info is None or self.n % int(self.p("frame_skip")) or msg.encoding not in DEPTH_ENCODINGS:
            return
        
        dtype, scale = DEPTH_ENCODINGS[msg.encoding]

        frame_id = str(self.p("frame_id")).strip()
        if frame_id:
            msg.header.frame_id = frame_id  # override the camera frame for all outputs
        s, max_r = int(self.p("stride")), float(self.p("max_range"))
        
        d=None

        if dtype == np.uint16:
            d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, : msg.width][::s, ::s]
            if d.shape != self.rays.shape[:2]:
                return
            
        elif dtype == np.float32:
            raw = np.frombuffer(msg.data, dtype=dtype)
            d = raw.reshape(msg.height, msg.step // raw.itemsize)[:, : msg.width][::s, ::s]
          
        else:
            self.get_logger().error("INVALID DATATYPE")
            return


        z =d.astype(np.float32) * scale


        



        self.valid_filter(z)  # sporadic readings (mostly-invalid pixels) -> as invalid
        near = float(self.p("near_clip"))
        if near > 0:
            z[z < near] = 0  # hand / held object in front of the camera -> as invalid
        pts = self.rays * z[..., None]  # xyz in the optical frame
        rng = np.linalg.norm(pts, axis=2)
        far = rng > max_r
        if str(self.p("floor_frame")).strip():  # floor (and reflections below it) -> as far: clear only
            floor = self.floor_mask(pts, msg.header)
            if floor is None:
                return
            far |= floor & (z > 0)
        if self.p("far_mode") == "free":  # keep far points (MoveIt: free-space ray only), moved to max_r + margin
            pts[far] *= ((max_r + float(self.p("far_margin"))) / rng[far])[:, None]
            keep = z > 0
        else:
            keep = (z > 0) & ~far
        pts, far_pts = pts[keep], far[keep]
        if float(self.p("box_size")) > 0:  # box density filter, hit points only
            ok = np.ones(len(pts), bool)
            ok[~far_pts] = self.box_filter(pts[~far_pts])
            pts, far_pts = pts[ok], far_pts[ok]
        res = float(self.p("dedup_resolution"))
        if res > 0:
            out = self.dedup(pts, far_pts, res, msg.header)
            if out is None:
                return
            pts, far_pts = out

        cloud = PointCloud2(
            header=msg.header,
            height=1,
            width=len(pts),
            is_bigendian=False,
            point_step=12,
            row_step=12 * len(pts),
            is_dense=True,
            fields=[PointField(name=a, offset=4 * i, datatype=PointField.FLOAT32, count=1) for i, a in enumerate("xyz")],
        )
        cloud.data = pts.astype(np.float32).tobytes()
        self.pub_pts.publish(cloud)

        img = d.copy()
        img[(z == 0) | far] = 0  # clipped depth image, for viewing (dropped pixels -> 0)
        self.info.header = msg.header
        self.pub_info.publish(self.info)
        self.pub_img.publish(
            Image(
                header=msg.header,
                height=img.shape[0],
                width=img.shape[1],
                encoding="16UC1",
                is_bigendian=msg.is_bigendian,
                step=img.shape[1] * 2,
                data=img.tobytes(),
            )
        )


def main():
    """Initialize ROS and spin the depth clip relay node."""
    rclpy.init()
    node = DepthClipRelay()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
