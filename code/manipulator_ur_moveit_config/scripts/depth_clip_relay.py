#!/usr/bin/env python3
"""Turn the RealSense depth image into a range-limited point cloud for MoveIt's octomap.

Why: the camera container runs without a depth clip, and MoveIt's DepthImageOctomapUpdater
can't "clear without inserting" (far pixels either cast no ray or become phantom voxels).
MoveIt's PointCloudOctomapUpdater can: it clips every point beyond its `max_range` to
max_range itself and ray-casts it as free space only (no voxel, ray length capped). So the
essential part is to KEEP pixels farther than max_range instead of zeroing them -> the space in
front of an empty (>2 m) background gets cleared. They are additionally pulled in along their
ray to max_range + far_margin; MoveIt treats them the same as the raw far points, but they
then lie on one shell, which lets the de-duplication merge them. Invalid pixels (0) are dropped.

De-duplication: many pixels hit the same octomap voxel. MoveIt (2.12.4) already merges points
into a set of cell keys and casts one ray per unique cell, so this does not make ray casting
cheaper. It reduces what comes before that merge: DDS transfer, the self-filter check and the
per-point transform (gain not benchmarked). The cloud is reduced to one real point per voxel
of the octomap grid in `map_frame` (dedup_resolution must equal octomap_resolution in
sensor3D.yaml; 0 disables it). Hits and clearing-only points are de-duplicated separately.
The cloud stays in the camera frame, since MoveIt uses the cloud frame as the ray origin.

In : /camera_gripper/depth/image_rect_raw + camera_info       (848x480 @ 30 Hz, 16UC1 mm)
Out: /camera_gripper/depth_clipped/points       PointCloud2 xyz, depth optical frame (424x240 @ 15 Hz)
     /camera_gripper/depth_clipped/image_rect_raw + camera_info  (far pixels -> 0; for viewing/debug)
frame_skip=n publishes every n-th camera frame (camera: 30 Hz).
far_mode=free (default) clears in front of far background; far_mode=zero drops far pixels (old behaviour).

Hand / held-object filter (both off by default). The camera is rigidly mounted above the Mia hand, so the hand and
any held object always appear in the same image region and close to the camera. Their pixels give real hand points
(which slip through MoveIt's self-filter) and sporadic random depths (the hand is inside the D435 minimum range),
which become ghost voxels behind the hand. Dropped pixels are removed COMPLETELY (no voxel and no clearing ray):
their readings are meaningless, a clearing ray would erase real voxels behind the hand.
near_clip  [m]  drop pixels with optical-axis depth z < near_clip (0 = off).
hand_zone  str  drop pixels inside polygon(s) in RAW camera image coordinates (848x480, independent of stride),
                "u,v u,v u,v ...", several polygons separated by ";"  ("" = off). Changeable at runtime.
min_valid  str  "m/n": use a pixel only if it was valid in >= m of the last n processed frames ("" = off).
                Real surfaces are valid in almost every frame; the hand pixels are mostly invalid and only give
                sporadic random depths, so this drops them without a fixed image region. Counted on the raw
                sensor validity (before near_clip / hand_zone). Cost: pixels that were invalid before need m frames.
box_size        [m]  box density filter on the hit points (0 = off): points are sorted into boxes of this edge
                     length (camera frame). A box with fewer than box_min_points / r^2 points (r = box range in m,
                     min 0.3; i.e. box_min_points is the threshold at 1 m) is sparse; if its 26 neighbour boxes hold
box_min_points       together fewer than box_nb_factor * that threshold, its points are dropped completely.
box_nb_factor        Offline test 26.11.: removes ghosts only at the cost of real points (esp. small/near ones).
persist    str  "m/k": publish a hit voxel (octomap grid in map_frame) only if it was hit in >= m of the last k
                processed frames, this one included ("" = off; needs dedup_resolution > 0). A random depth lands in a
                different voxel each frame, a real surface in the same one. Dropped hits are removed completely (no
                voxel, no clearing ray). Works on 3D points: not visible in the debug image. Cost: new obstacles
                appear up to m-1 frames later; thin / intermittently seen objects may be lost.
"""
from collections import deque
import numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import Image, CameraInfo, PointCloud2, PointField
from tf2_ros import Buffer, TransformListener


class DepthClipRelay(Node):
    def __init__(self):
        super().__init__("depth_clip_relay")
        for name, default in (("max_range", 2.0), ("far_margin", 0.05), ("far_mode", "free"),
                              ("stride", 2), ("frame_skip", 2),
                              ("dedup_resolution", 0.02), ("map_frame", "world"),
                              ("near_clip", 0.0), ("hand_zone", ""), ("min_valid", ""),
                              ("box_size", 0.0), ("box_min_points", 50.0), ("box_nb_factor", 6.0),
                              ("persist", "")):
            self.declare_parameter(name, default)
        self.info, self.rays, self.ray_key, self.n = None, None, None, 0
        self.zone_key, self.zone_mask = None, None
        self.valid_hist, self.valid_key, self.valid_mn = None, None, None
        self.persist_hist, self.persist_key, self.persist_mk = None, None, None
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=True)
        out_qos = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)
        self.pub_pts = self.create_publisher(PointCloud2, "/camera_gripper/depth_clipped/points", out_qos)
        self.pub_img = self.create_publisher(Image, "/camera_gripper/depth_clipped/image_rect_raw", out_qos)
        self.pub_info = self.create_publisher(CameraInfo, "/camera_gripper/depth_clipped/camera_info", out_qos)
        self.create_subscription(CameraInfo, "/camera_gripper/depth/camera_info", self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, "/camera_gripper/depth/image_rect_raw", self.on_image, qos_profile_sensor_data)

    def p(self, name):
        return self.get_parameter(name).value

    def on_info(self, msg):
        s = int(self.p("stride"))
        msg.width, msg.height = -(-msg.width // s), -(-msg.height // s)   # = size of d[::s, ::s]
        k, p = list(msg.k), list(msg.p)
        for i in (0, 2, 4, 5): k[i] /= s       # fx, cx, fy, cy
        for i in (0, 2, 5, 6): p[i] /= s
        msg.k, msg.p = k, p
        key = (msg.width, msg.height, *map(float, k))
        if key != self.ray_key:                              # (re)compute pixel rays when intrinsics change
            self.ray_key = key
            u, v = np.meshgrid(np.arange(msg.width), np.arange(msg.height))
            self.rays = np.dstack(((u - k[2]) / k[0], (v - k[5]) / k[4], np.ones(u.shape))).astype(np.float32)  # z = 1
        self.info = msg

    def zone(self, shape, s):
        """Mask (strided image) of the pixels inside the hand_zone polygons, None if no zone. Cached until it changes."""
        txt = str(self.p("hand_zone")).strip()
        key = (txt, shape, s)
        if key != self.zone_key:
            self.zone_key, self.zone_mask = key, None
            try:
                polys = [np.array([[float(c) for c in pt.split(",")] for pt in poly.split()])
                         for poly in txt.split(";") if poly.strip()]
                if any(P.ndim != 2 or P.shape[1] != 2 or len(P) < 3 for P in polys):
                    raise ValueError("each polygon needs >= 3 points 'u,v'")
            except ValueError as ex:
                self.get_logger().error(f"hand_zone ignored (format 'u,v u,v u,v;...'): {ex}")
                return None
            if polys:
                v, u = np.mgrid[0:shape[0], 0:shape[1]] * s          # raw-image coordinates of the strided pixels
                m = np.zeros(shape, bool)
                for P in polys:                                     # even-odd rule
                    inside = np.zeros(shape, bool)
                    for (x1, y1), (x2, y2) in zip(P, np.roll(P, -1, axis=0)):
                        if y1 != y2:
                            inside ^= ((y1 > v) != (y2 > v)) & (u < x1 + (v - y1) * (x2 - x1) / (y2 - y1))
                    m |= inside
                self.zone_mask = m
                self.get_logger().info(f"hand_zone: {len(polys)} polygon(s), {m.mean() * 100:.1f} % of the image dropped")
        return self.zone_mask

    def valid_filter(self, z):
        """min_valid "m/n": set pixels to 0 that were valid (raw) in fewer than m of the last n frames. In place."""
        txt = str(self.p("min_valid")).strip()
        if txt != self.valid_key:                                   # parameter changed: parse, restart history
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
        z[np.count_nonzero(np.stack(self.valid_hist), axis=0) < m] = 0    # during the first m-1 frames: all dropped

    def box_filter(self, P):
        """Keep mask for hit points P (N,3, camera frame): drop points in sparse boxes with sparse neighbourhood."""
        box = float(self.p("box_size"))
        if box <= 0 or len(P) == 0:
            return np.ones(len(P), bool)
        k = np.floor(P / box).astype(np.int64) + (1 << 20)
        hsh = (k[:, 0] << 42) | (k[:, 1] << 21) | k[:, 2]
        u, inv, cnt = np.unique(hsh, return_inverse=True, return_counts=True)
        ck = np.stack([(u >> 42) & 0x1FFFFF, (u >> 21) & 0x1FFFFF, u & 0x1FFFFF], 1)
        r = np.linalg.norm((ck - (1 << 20) + 0.5) * box, axis=1)
        thr = np.maximum(float(self.p("box_min_points")) / np.maximum(r, 0.3) ** 2, 1.0)   # expected density ~ 1/r^2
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

    def persist_filter(self, vox):
        """persist "m/k": keep mask for hit voxels (unique ids) hit in >= m of the last k frames (incl. this one)."""
        txt = str(self.p("persist")).strip()
        if txt != self.persist_key:                                 # parameter changed: parse, restart history
            self.persist_key, self.persist_mk, self.persist_hist = txt, None, None
            if txt:
                try:
                    m, k = (int(x) for x in txt.split("/"))
                    if not 1 <= m <= k:
                        raise ValueError("need 1 <= m <= k")
                    self.persist_mk, self.persist_hist = (m, k), deque(maxlen=k - 1)
                    self.get_logger().info(f"persist: hit voxel used if hit in >= {m} of the last {k} frames")
                except ValueError as ex:
                    self.get_logger().error(f"persist ignored (format 'm/k', e.g. '2/3'): {ex}")
        if self.persist_mk is None:
            return np.ones(len(vox), bool)
        cnt = np.ones(len(vox), np.int32)                           # hit in this frame
        for prev in self.persist_hist:
            cnt += np.isin(vox, prev, assume_unique=True)
        self.persist_hist.append(vox)                               # store ALL hits of this frame, not only the kept ones
        return cnt >= self.persist_mk[0]

    def dedup(self, pts, far, res, header):
        """Keep one real point per voxel of the octomap grid (in map_frame); hits and far points separately.
        Returns (points, far flags, voxel ids) or None without TF."""
        # The TF only groups points into voxels (the points themselves are not moved), so a slightly
        # older TF is fine: use the image time if available, otherwise the latest TF. Never block.
        tf = None
        for stamp in (Time.from_msg(header.stamp), Time()):
            try:
                tf = self.tf_buffer.lookup_transform(self.p("map_frame"), header.frame_id, stamp).transform
                break
            except Exception as ex:
                err = ex
        if tf is None:
            self.get_logger().warn(f"No TF {self.p('map_frame')} <- {header.frame_id}, skipping frame: {err}",
                                   throttle_duration_sec=5.0)
            return None
        x, y, z, w = tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w
        rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]], dtype=np.float32)
        t = np.array([tf.translation.x, tf.translation.y, tf.translation.z], dtype=np.float32)
        key = np.floor((pts @ rot.T + t) / res).astype(np.int64) + (1 << 19)   # octomap grid cell (20 bit / axis)
        vox = ((key[:, 0] << 20) | key[:, 1]) << 20 | key[:, 2]               # voxel id in map_frame
        _, idx = np.unique(vox << 1 | far, return_index=True)                  # + hit/far flag
        return pts[idx], far[idx], vox[idx]

    def on_image(self, msg):
        self.n += 1
        if self.info is None or self.n % int(self.p("frame_skip")) or msg.encoding != "16UC1":
            return
        s, max_r = int(self.p("stride")), float(self.p("max_range"))
        d = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, : msg.width][::s, ::s]
        if d.shape != self.rays.shape[:2]:
            return
        z = d.astype(np.float32) * 0.001
        self.valid_filter(z)                                 # sporadic readings (mostly-invalid pixels) -> as invalid
        near = float(self.p("near_clip"))
        if near > 0:
            z[z < near] = 0                                  # hand / held object in front of the camera -> as invalid
        zm = self.zone(z.shape, s)
        if zm is not None:
            z[zm] = 0                                        # hand / grasp region of the image -> as invalid
        pts = self.rays * z[..., None]                       # xyz in the optical frame
        rng = np.linalg.norm(pts, axis=2)
        far = rng > max_r
        if self.p("far_mode") == "free":                     # keep far points (MoveIt: free-space ray only), pulled in for de-dup
            pts[far] *= ((max_r + float(self.p("far_margin"))) / rng[far])[:, None]
            keep = z > 0
        else:
            keep = (z > 0) & ~far
        pts, far_pts = pts[keep], far[keep]
        if float(self.p("box_size")) > 0:                    # box density filter, hit points only
            ok = np.ones(len(pts), bool); ok[~far_pts] = self.box_filter(pts[~far_pts])
            pts, far_pts = pts[ok], far_pts[ok]
        res = float(self.p("dedup_resolution"))
        if res > 0:
            out = self.dedup(pts, far_pts, res, msg.header)
            if out is None:
                return
            pts, far_pts, vox = out
            ok = np.ones(len(pts), bool)
            ok[~far_pts] = self.persist_filter(vox[~far_pts])         # dropped hit = no voxel, no clearing ray
            pts = pts[ok]
        elif str(self.p("persist")).strip():
            self.get_logger().warn("persist ignored: needs dedup_resolution > 0", throttle_duration_sec=5.0)

        cloud = PointCloud2(header=msg.header, height=1, width=len(pts), is_bigendian=False,
                            point_step=12, row_step=12 * len(pts), is_dense=True,
                            fields=[PointField(name=a, offset=4 * i, datatype=PointField.FLOAT32, count=1)
                                    for i, a in enumerate("xyz")])
        cloud.data = pts.astype(np.float32).tobytes()
        self.pub_pts.publish(cloud)

        img = d.copy(); img[(z == 0) | far] = 0               # clipped depth image, for viewing (dropped pixels -> 0)
        self.info.header = msg.header
        self.pub_info.publish(self.info)
        self.pub_img.publish(Image(header=msg.header, height=img.shape[0], width=img.shape[1], encoding="16UC1",
                                   is_bigendian=msg.is_bigendian, step=img.shape[1] * 2, data=img.tobytes()))


def main():
    rclpy.init()
    rclpy.spin(DepthClipRelay())


if __name__ == "__main__":
    main()
