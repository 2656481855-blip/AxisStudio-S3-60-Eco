#!/usr/bin/env python3
"""Pure HGGD (Heatmap-Guided 6-DoF Grasp Detection) CUDA ROS 2 node.

Pure HGGD workflow (NO global 3D tabletop point-cloud preprocessing or 3D cloud rendering):
  1. AnchorGraspNet predicts 2D graspability heatmap (loc_map) + 2D rotated grasp anchors (rect_gg).
  2. PointMultiGraspNet refines local 6-DoF grasps around the top heatmap peaks + GPU collision + NMS.
  3. Publishes:
     - /estun/hggd/heatmap_image    : Jet-colormap graspability heatmap overlaid on RGB
     - /estun/hggd/grasp_rect_image : Top-K 2D/6-DoF grasp rectangles & jaw closing lines on RGB
     - /estun/grasp/viz_state       : Lightweight JSON (<4 KB, zero pointcloud) for dashboard & MoveIt
"""

from __future__ import annotations

import argparse
import json
import math
import sys
import threading
import time
from pathlib import Path
from typing import Optional, Tuple

import cv2
import numpy as np
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String

from grasp_core import (
    GraspStabilizer,
    RobotModel,
    adapt_graspnet_candidates,
    calibration_transforms,
    load_simple_yaml,
)

JOINT_ORDER = ("Joint1", "Joint2", "Joint3", "Joint4", "Joint5", "Joint6")
DEFAULT_OBS_JOINTS_DEG = [70.69, 22.23, 40.49, -14.65, 73.59, 78.06]


def parse_args() -> argparse.Namespace:
    here = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description="Pure HGGD live heatmap 6-DoF grasp node")
    parser.add_argument("--config", default=str(here / "config" / "grasp_pipeline.yaml"))
    parser.add_argument("--hggd-dir", default="~/third_party/HGGD")
    parser.add_argument("--checkpoint", default="~/third_party/HGGD/realsense_checkpoint")
    parser.add_argument("--center-num", type=int, default=48)
    parser.add_argument("--all-points-num", type=int, default=25600)
    parser.add_argument("--group-num", type=int, default=512)
    parser.add_argument("--local-k", type=int, default=10)
    parser.add_argument("--heatmap-thres", type=float, default=0.01)
    parser.add_argument("--top-k", type=int, default=25)
    parser.add_argument("--rate-hz", type=float, default=2.0)
    parser.add_argument("--color-topic", default="/camera/camera/color/image_raw")
    parser.add_argument("--depth-topic", default="/camera/camera/aligned_depth_to_color/image_raw")
    parser.add_argument("--camera-info-topic", default="/camera/camera/color/camera_info")
    return parser.parse_args()


def _draw_grasp_rects_bgr(
    rgb_640x360: np.ndarray,
    rect_gg,
    top_n: int = 10,
) -> np.ndarray:
    """Draw HGGD 2D grasp rectangles (parallel jaws + closing bar) directly on 640x360 BGR image."""
    vis = cv2.cvtColor(rgb_640x360, cv2.COLOR_RGB2BGR)
    if rect_gg is None or rect_gg.size == 0:
        cv2.putText(vis, "HGGD: waiting for grasp peaks...", (14, 28), cv2.FONT_HERSHEY_SIMPLEX, 0.65, (148, 163, 184), 2)
        return vis

    # rect_gg.centers are in (1280, 720) space -> scale by 0.5 to (640, 360)
    n = min(rect_gg.size, top_n)
    order = np.argsort(-rect_gg.scores)[:n]
    for rank, idx in enumerate(order):
        cx, cy = float(rect_gg.centers[idx, 0]) * 0.5, float(rect_gg.centers[idx, 1]) * 0.5
        w = max(12.0, float(rect_gg.widths[idx]) * 0.5)
        h = max(8.0, float(rect_gg.heights[idx]) * 0.5)
        th = float(rect_gg.thetas[idx])
        sc = float(rect_gg.scores[idx])

        # Closing axis vector (cos th, -sin th), jaw plate vector (sin th, cos th)
        dx, dy = math.cos(th) * (w * 0.5), -math.sin(th) * (w * 0.5)
        nx, ny = math.sin(th) * (h * 0.5), math.cos(th) * (h * 0.5)

        p1 = (int(cx - dx - nx), int(cy - dy - ny))
        p2 = (int(cx - dx + nx), int(cy - dy + ny))
        p3 = (int(cx + dx + nx), int(cy + dy + ny))
        p4 = (int(cx + dx - nx), int(cy + dy - ny))

        is_top1 = rank == 0
        jaw_col = (34, 197, 94) if is_top1 else (56, 189, 248)
        bar_col = (250, 204, 21) if is_top1 else (148, 163, 184)
        lw = 3 if is_top1 else 1
        # Parallel jaw plates (left & right)
        cv2.line(vis, p1, p2, jaw_col, lw + 1, cv2.LINE_AA)
        cv2.line(vis, p3, p4, jaw_col, lw + 1, cv2.LINE_AA)
        # Closing span edges
        cv2.line(vis, p2, p3, bar_col, lw, cv2.LINE_AA)
        cv2.line(vis, p4, p1, bar_col, lw, cv2.LINE_AA)
        if is_top1:
            cv2.circle(vis, (int(cx), int(cy)), 4, (34, 197, 94), -1)
            cv2.putText(
                vis,
                f"Top1 {sc:.2f}",
                (max(6, int(cx) - 36), max(20, int(cy) - 12)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.55,
                (34, 197, 94),
                2,
                cv2.LINE_AA,
            )
    return vis


class HGGDEngine:
    """Self-contained CUDA wrapper for THU-VCLab/HGGD returning (N, 17) grasps + heatmap + rect overlay."""

    def __init__(self, hggd_dir: Path, checkpoint_path: Path, args: argparse.Namespace) -> None:
        hggd_dir = hggd_dir.expanduser().resolve()
        checkpoint_path = checkpoint_path.expanduser().resolve()
        if str(hggd_dir) not in sys.path:
            sys.path.insert(0, str(hggd_dir))

        import torch
        import torch.nn.functional as F
        from dataset import config as hggd_config
        from dataset.evaluation import (
            anchor_output_process,
            collision_detect,
            detect_2d_grasp,
            detect_6d_grasp_multi,
        )
        from dataset.pc_dataset_tools import data_process, feature_fusion
        from models.anchornet import AnchorGraspNet
        from models.localgraspnet import PointMultiGraspNet

        self.torch = torch
        self.F = F
        self.hggd_config = hggd_config
        self.anchor_output_process = anchor_output_process
        self.collision_detect = collision_detect
        self.detect_2d_grasp = detect_2d_grasp
        self.detect_6d_grasp_multi = detect_6d_grasp_multi
        self.data_process = data_process
        self.feature_fusion = feature_fusion

        self.device = torch.device("cuda:0" if torch.cuda.is_available() else "cpu")
        self.args = args

        self.anchornet = AnchorGraspNet(in_dim=4, ratio=8, anchor_k=6).to(self.device).eval()
        self.localnet = PointMultiGraspNet(info_size=3, k_cls=49).to(self.device).eval()

        ckpt = torch.load(str(checkpoint_path), map_location=self.device)
        self.anchornet.load_state_dict(ckpt["anchor"])
        self.localnet.load_state_dict(ckpt["local"])
        self.anchors = {"gamma": ckpt["gamma"].to(self.device), "beta": ckpt["beta"].to(self.device)}

        self._cached_intr_key: Optional[Tuple[float, float, float, float]] = None
        self._px_full = None
        self._py_full = None
        self._px_down = None
        self._py_down = None

    def _ensure_pixel_maps(self, fx: float, fy: float, cx: float, cy: float) -> None:
        key = (round(fx, 3), round(fy, 3), round(cx, 3), round(cy, 3))
        if key == self._cached_intr_key:
            return
        K_1280 = np.array([[fx, 0.0, cx], [0.0, fy, cy], [0.0, 0.0, 1.0]], dtype=np.float64)
        self.hggd_config.set_custom_intrinsic(K_1280)

        ym, xm = np.meshgrid(np.arange(720), np.arange(1280))
        self._px_full = self.torch.from_numpy((xm - cx) / fx).float().to(self.device)
        self._py_full = self.torch.from_numpy((ym - cy) / fy).float().to(self.device)

        ym8, xm8 = np.meshgrid(np.arange(45), np.arange(80))
        fac = 1280.0 / 80.0
        self._px_down = self.torch.from_numpy((xm8 - cx / fac) / (fx / fac)).float().to(self.device)
        self._py_down = self.torch.from_numpy((ym8 - cy / fac) / (fy / fac)).float().to(self.device)
        self._cached_intr_key = key

    def infer_rgbd(
        self,
        color_rgb: np.ndarray,
        depth_mm: np.ndarray,
        intrinsics: Tuple[float, float, float, float],
    ) -> Tuple[np.ndarray, Optional[np.ndarray], Optional[np.ndarray], int]:
        """Run pure HGGD on RGB-D and return (grasp_array [N,17], heatmap_bgr, rect_bgr, num_2d_peaks)."""
        torch = self.torch
        F = self.F
        h, w = depth_mm.shape[:2]
        fx, fy, cx, cy = intrinsics

        if depth_mm.dtype == np.uint16:
            d_mm = depth_mm.astype(np.float32)
        else:
            d_mm = depth_mm.astype(np.float32) * (1000.0 if float(np.nanmax(depth_mm)) < 20.0 else 1.0)
        d_mm = np.nan_to_num(d_mm, nan=0.0, posinf=0.0, neginf=0.0)

        if (w, h) == (640, 480):
            y0 = 60
            rgb_small = color_rgb[y0 : y0 + 360, :, :]
            d_crop = d_mm[y0 : y0 + 360, :]
            rgb_1280 = cv2.resize(rgb_small, (1280, 720), interpolation=cv2.INTER_LINEAR)
            d_1280 = cv2.resize(d_crop, (1280, 720), interpolation=cv2.INTER_NEAREST)
            self._ensure_pixel_maps(fx * 2.0, fy * 2.0, cx * 2.0, (cy - y0) * 2.0)
        elif (w, h) == (1280, 720):
            rgb_1280 = color_rgb
            d_1280 = d_mm
            rgb_small = cv2.resize(color_rgb, (640, 360), interpolation=cv2.INTER_AREA)
            self._ensure_pixel_maps(fx, fy, cx, cy)
        else:
            sx, sy = 1280.0 / float(w), 720.0 / float(h)
            rgb_1280 = cv2.resize(color_rgb, (1280, 720), interpolation=cv2.INTER_LINEAR)
            d_1280 = cv2.resize(d_mm, (1280, 720), interpolation=cv2.INTER_NEAREST)
            rgb_small = cv2.resize(color_rgb, (640, 360), interpolation=cv2.INTER_AREA)
            self._ensure_pixel_maps(fx * sx, fy * sy, cx * sx, cy * sy)

        d_1280 = np.clip(d_1280, 0.0, 1200.0)
        ori_rgb = torch.from_numpy(rgb_1280.astype(np.float32) / 255.0).permute(2, 1, 0)[None].to(self.device)
        ori_depth = torch.from_numpy(d_1280).T[None].to(self.device)

        with torch.no_grad():
            cur_z = ori_depth / 1000.0
            mask = ori_depth[0] > 0
            valid_cnt = int(mask.sum().item())
            if valid_cnt < 256:
                empty_vis = _draw_grasp_rects_bgr(rgb_small, None)
                return np.zeros((0, 17), dtype=np.float32), empty_vis, empty_vis, 0

            pts = torch.stack([self._px_full * cur_z[0], self._py_full * cur_z[0], cur_z[0]], dim=-1)[mask]
            cols = ori_rgb[0][:, mask].T
            n_req = self.args.all_points_num
            idx = (
                torch.randperm(valid_cnt, device=self.device)[:n_req]
                if valid_cnt >= n_req
                else torch.randint(0, valid_cnt, (n_req,), device=self.device)
            )
            view_points = torch.cat([pts[idx], cols[idx]], dim=1)[None]

            ds_d = F.interpolate(ori_depth[:, None], size=(80, 45), mode="nearest").squeeze(1)
            zs = ds_d / 1000.0
            xyzs = torch.stack([self._px_down * zs[0], self._py_down * zs[0], zs[0]], dim=-1)[None].permute(0, 3, 1, 2)

            rgb_in = F.interpolate(ori_rgb, (640, 360))
            depth_in = F.interpolate(ori_depth[None], (640, 360))[0] / 1000.0
            depth_in = torch.clip(depth_in - depth_in.mean(), -1.0, 1.0)
            x = torch.cat([depth_in[None], rgb_in], dim=1)

            pred_2d, perpoint_features = self.anchornet(x)
            loc_map, cls_mask, th_off, h_off, w_off = self.anchor_output_process(*pred_2d, sigma=10)

            # 1) Pure HGGD 2D graspability heatmap overlay
            hm = loc_map.squeeze().T  # (360, 640)
            hm_norm = np.clip((hm - hm.min()) / (hm.max() - hm.min() + 1e-6) * 255.0, 0, 255).astype(np.uint8)
            hm_color = cv2.applyColorMap(hm_norm, cv2.COLORMAP_JET)
            hm_overlay = cv2.addWeighted(cv2.cvtColor(rgb_small, cv2.COLOR_RGB2BGR), 0.55, hm_color, 0.45, 0)

            rect_gg = self.detect_2d_grasp(
                loc_map,
                cls_mask,
                th_off,
                h_off,
                w_off,
                ratio=8,
                anchor_k=6,
                anchor_w=50.0,
                anchor_z=20.0,
                mask_thre=self.args.heatmap_thres,
                center_num=self.args.center_num,
                grid_size=8,
                grasp_nms=8,
                reduce="max",
            )
            num_2d_peaks = int(rect_gg.size)
            if num_2d_peaks == 0:
                return np.zeros((0, 17), dtype=np.float32), hm_overlay, _draw_grasp_rects_bgr(rgb_small, None), 0

            # 2) HGGD local 6-DoF refinement around heatmap peaks
            points_all = self.feature_fusion(view_points[..., :3], perpoint_features, xyzs)
            rect_ggs = [rect_gg]
            pc_group, valid_local_centers = self.data_process(
                points_all,
                ori_depth,
                rect_ggs,
                self.args.center_num,
                self.args.group_num,
                (640, 360),
                min_points=32,
                is_training=False,
            )
            rect_gg = rect_ggs[0]
            if rect_gg.size == 0 or len(pc_group) == 0:
                return np.zeros((0, 17), dtype=np.float32), hm_overlay, _draw_grasp_rects_bgr(rgb_small, None), num_2d_peaks

            points_all = points_all.squeeze()
            g_info = torch.from_numpy(
                np.vstack([rect_gg.thetas[None], rect_gg.widths[None], rect_gg.depths[None]]).T
            ).float().to(self.device)
            _, pred, offset = self.localnet(pc_group, g_info)
            _, pred_rect_gg = self.detect_6d_grasp_multi(
                rect_gg, pred, offset, valid_local_centers, (640, 360), self.anchors, k=self.args.local_k
            )
            rect_overlay = _draw_grasp_rects_bgr(rgb_small, pred_rect_gg if pred_rect_gg.size > 0 else rect_gg, top_n=10)
            if pred_rect_gg.size == 0:
                return np.zeros((0, 17), dtype=np.float32), hm_overlay, rect_overlay, num_2d_peaks

            pred_grasp = pred_rect_gg.to_6d_grasp_group(depth=0.02)
            pred_gg, _ = self.collision_detect(points_all, pred_grasp, mode="graspnet")
            pred_gg = pred_gg.nms()
            if len(pred_gg) == 0:
                return np.zeros((0, 17), dtype=np.float32), hm_overlay, rect_overlay, num_2d_peaks
            pred_gg.sort()

            n_out = min(len(pred_gg), self.args.top_k)
            arr = np.zeros((n_out, 17), dtype=np.float32)
            arr[:, 0] = pred_gg.scores[:n_out]
            arr[:, 1] = pred_gg.widths[:n_out]
            arr[:, 2] = pred_gg.heights[:n_out]
            arr[:, 3] = pred_gg.depths[:n_out]
            arr[:, 4:13] = pred_gg.rotations[:n_out].reshape(n_out, 9)
            arr[:, 13:16] = pred_gg.translations[:n_out]
            arr[:, 16] = -1.0
            return arr, hm_overlay, rect_overlay, num_2d_peaks


class HGGDVizNode(Node):
    def __init__(self, args: argparse.Namespace) -> None:
        super().__init__("estun_hggd_viz_node")
        self.args = args
        self.cfg = load_simple_yaml(Path(args.config))
        self.robot_model = RobotModel()
        self.T_link6_tcp, self.T_link6_cam = calibration_transforms(self.cfg)
        scfg = self.cfg.get("stabilizer", {})
        self.stabilizer = GraspStabilizer(
            window_frames=scfg.get("window_frames", 5),
            min_cluster_hits=scfg.get("min_cluster_hits", 3),
            pos_tol_m=scfg.get("pos_tol_m", 0.020),
            rot_tol_deg=scfg.get("rot_tol_deg", 20.0),
        )
        self.bridge = CvBridge()
        self.lock = threading.Lock()
        self.color: Optional[np.ndarray] = None
        self.depth: Optional[np.ndarray] = None
        self.intrinsics = None
        self.joints_rad = None
        self.joints_time = 0.0
        self.frame_seq = 0

        self.get_logger().info("Loading Pure HGGD CUDA model (realsense_checkpoint)...")
        self.engine = HGGDEngine(Path(args.hggd_dir), Path(args.checkpoint), args)
        self.get_logger().info(f"Pure HGGD ready on {self.engine.device} (no 3D pointcloud overhead).")

        reliable = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        self.viz_pub = self.create_publisher(String, "/estun/grasp/viz_state", reliable)
        self.hm_pub = self.create_publisher(Image, "/estun/hggd/heatmap_image", reliable)
        self.rect_pub = self.create_publisher(Image, "/estun/hggd/grasp_rect_image", reliable)

        self.create_subscription(Image, args.color_topic, self._on_color, qos_profile_sensor_data)
        self.create_subscription(Image, args.depth_topic, self._on_depth, qos_profile_sensor_data)
        self.create_subscription(CameraInfo, args.camera_info_topic, self._on_info, qos_profile_sensor_data)
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_timer(1.0 / max(0.25, args.rate_hz), self._tick)

    def _on_color(self, msg: Image) -> None:
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")
        with self.lock:
            self.color = np.asarray(img).copy()

    def _on_depth(self, msg: Image) -> None:
        img = self.bridge.imgmsg_to_cv2(msg, desired_encoding="passthrough")
        with self.lock:
            self.depth = np.asarray(img).copy()

    def _on_info(self, msg: CameraInfo) -> None:
        with self.lock:
            self.intrinsics = (float(msg.k[0]), float(msg.k[4]), float(msg.k[2]), float(msg.k[5]))

    def _on_joints(self, msg: JointState) -> None:
        name_map = {n: float(v) for n, v in zip(msg.name, msg.position)}
        if all(k in name_map for k in JOINT_ORDER):
            q = [name_map[k] for k in JOINT_ORDER]
        elif len(msg.position) >= 6:
            q = [float(x) for x in msg.position[:6]]
        else:
            return
        with self.lock:
            self.joints_rad = q
            self.joints_time = time.monotonic()

    def _tick(self) -> None:
        now = time.monotonic()
        with self.lock:
            if self.color is None or self.depth is None or self.intrinsics is None:
                return
            color = self.color.copy()
            depth = self.depth.copy()
            intr = self.intrinsics
            if self.joints_rad is not None and (now - self.joints_time) < 2.5:
                q = list(self.joints_rad)
                joint_source = "live_joint_states"
            else:
                q = [math.radians(v) for v in DEFAULT_OBS_JOINTS_DEG]
                joint_source = "default_obs_pose"

        t0 = time.monotonic()
        T_base_link6 = self.robot_model.fk(q, "base_link", "link6")
        T_base_cam = T_base_link6 @ self.T_link6_cam

        raw_grasps, hm_overlay, rect_overlay, num_2d_peaks = self.engine.infer_rgbd(color, depth, intr)
        candidates, counts = adapt_graspnet_candidates(raw_grasps, T_base_cam, self.T_link6_tcp, self.cfg)
        locked = self.stabilizer.update(candidates)
        infer_ms = round((time.monotonic() - t0) * 1000.0, 1)

        stamp = self.get_clock().now().to_msg()
        if hm_overlay is not None:
            hm_msg = self.bridge.cv2_to_imgmsg(hm_overlay, encoding="bgr8")
            hm_msg.header.stamp = stamp
            self.hm_pub.publish(hm_msg)
        if rect_overlay is not None:
            rect_msg = self.bridge.cv2_to_imgmsg(rect_overlay, encoding="bgr8")
            rect_msg.header.stamp = stamp
            self.rect_pub.publish(rect_msg)

        self.frame_seq += 1
        payload = {
            "engine": "HGGD",
            "seq": self.frame_seq,
            "infer_ms": infer_ms,
            "num_2d_peaks": num_2d_peaks,
            "joint_source": joint_source,
            "joints_rad": [round(x, 6) for x in q],
            "joints_deg": [round(math.degrees(x), 2) for x in q],
            "filter_counts": counts,
            "candidates": candidates[:12],
            "locked": locked,
        }
        self.viz_pub.publish(String(data=json.dumps(payload, ensure_ascii=False)))
        if self.frame_seq == 1 or self.frame_seq % 5 == 0:
            self.get_logger().info(
                f"[Pure-HGGD] frame={self.frame_seq} ({infer_ms}ms) peaks2d={num_2d_peaks} "
                f"6dof={counts['input']}->valid={counts['accepted']} locked={locked is not None}"
            )


def main() -> None:
    args = parse_args()
    rclpy.init()
    node = HGGDVizNode(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
