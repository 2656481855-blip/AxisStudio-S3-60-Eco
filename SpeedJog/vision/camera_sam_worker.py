"""Windows RGB-D / SAM2 worker. JSON lines only; no robot or network interface.

Uses existing SAM2.1 Small and the installed RealSense SDK without changing the
SRTP checkout. Coordinates: RGB pixels; depth/XYZ metres; camera X right, Y down,
Z forward. Alignment does not imply simultaneous RGB/depth exposure.
"""
from __future__ import annotations

import argparse
import copy
from contextlib import nullcontext
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import threading
import time
import uuid

import cv2
import numpy as np

PROJECT = Path(__file__).resolve().parents[2]
MODEL_CONFIG = "configs/sam2.1/sam2.1_hiera_s.yaml"
WEIGHTS = PROJECT / ".model-tools/checkpoints/sam2.1_hiera_small.pt"
WIDTH, HEIGHT = 640, 480
CLOUD_DISPLAY_MAX_POINTS = 150000


def load_realsense():
    try:
        import pyrealsense2 as rs
        return rs
    except ModuleNotFoundError:
        pass
    # Load only the matching SDK package, never an entire foreign environment.
    abi = f"cp{sys.version_info.major}{sys.version_info.minor}"
    candidates = [Path(__file__).parent / "vendor/pyrealsense2",
                  Path(__file__).resolve().parents[2] / "camera_lib/pyrealsense2",
                  PROJECT / ".venv-fastsam/Lib/site-packages/pyrealsense2"]
    for package in candidates:
        if not (package / "__init__.py").is_file() or not list(package.glob(f"pyrealsense2.{abi}-*.pyd")):
            continue
        spec = importlib.util.spec_from_file_location("pyrealsense2", package / "__init__.py",
                                                     submodule_search_locations=[str(package)])
        module = importlib.util.module_from_spec(spec)
        sys.modules["pyrealsense2"] = module
        try:
            spec.loader.exec_module(module)
        except Exception:
            sys.modules.pop("pyrealsense2", None)
            raise
        return module
    raise RuntimeError(f"未找到与 Python {sys.version_info.major}.{sys.version_info.minor} 兼容的 RealSense SDK")


def intrinsic_dict(intr):
    return dict(width=intr.width, height=intr.height, fx=float(intr.fx), fy=float(intr.fy),
                ppx=float(intr.ppx), ppy=float(intr.ppy), model=str(intr.model), coeffs=list(intr.coeffs))


def enable_color_auto(device, rs):
    saved = []
    try:
        for sensor in device.query_sensors():
            if not any(p.stream_type() == rs.stream.color for p in sensor.get_stream_profiles()):
                continue
            settings = {}
            for name in ("enable_auto_exposure", "enable_auto_white_balance", "exposure", "gain", "white_balance"):
                option = getattr(rs.option, name)
                if sensor.supports(option) and not sensor.is_option_read_only(option):
                    settings[name] = (option, sensor.get_option(option))
            saved.append((sensor, settings))
            for name in ("enable_auto_exposure", "enable_auto_white_balance"):
                if name in settings:
                    sensor.set_option(settings[name][0], 1)
    except Exception:
        restore_color_settings(saved)
        raise
    return saved


def restore_color_settings(saved):
    for sensor, settings in reversed(saved):
        for auto, manual in (("enable_auto_exposure", ("exposure", "gain")),
                             ("enable_auto_white_balance", ("white_balance",))):
            if auto not in settings:
                continue
            option, original = settings[auto]
            # Manual values matter when restoring manual operation. For an
            # originally automatic stream, restore the mode and let it adapt.
            if original == 0:
                sensor.set_option(option, 0)
                for name in manual:
                    if name in settings:
                        sensor.set_option(*settings[name])
            sensor.set_option(option, original)


class Camera:
    def __init__(self, on_frame=None):
        self.lock = threading.Lock()
        self.stop_event = threading.Event()
        self.ready_event = threading.Event()
        self.thread = None
        self.latest = None
        self.error = ""
        self.serial = ""
        self.sequence = 0
        self.on_frame = on_frame

    def start(self, serial=None):
        if self.thread and self.thread.is_alive():
            if serial and serial != self.serial:
                raise ValueError("相机已打开，先停止再切换序列号")
            return self.status()
        rs = load_realsense()
        devices = list(rs.context().query_devices())
        available = [d.get_info(rs.camera_info.serial_number) for d in devices]
        if serial is None:
            if len(available) != 1:
                raise RuntimeError(f"需要明确相机序列号，当前设备：{available}")
            serial = available[0]
        if not isinstance(serial, str) or serial not in available:
            raise ValueError("指定的 RealSense 相机未连接")
        self.serial, self.error, self.latest = serial, "", None
        self.stop_event.clear()
        self.ready_event.clear()
        self.thread = threading.Thread(target=self._run, name="vision-rgbd", daemon=True)
        self.thread.start()
        if not self.ready_event.wait(8) or self.error or self.latest is None:
            error = self.error or "相机启动超时"
            self.stop()
            raise RuntimeError(error)
        return self.status()

    def _run(self):
        pipeline, started, saved_settings = None, False, []
        try:
            rs = load_realsense()
            pipeline, config = rs.pipeline(), rs.config()
            config.enable_device(self.serial)
            config.enable_stream(rs.stream.color, WIDTH, HEIGHT, rs.format.rgb8, 30)
            config.enable_stream(rs.stream.depth, WIDTH, HEIGHT, rs.format.z16, 30)
            profile = pipeline.start(config)
            started = True
            device = profile.get_device()
            if device.get_info(rs.camera_info.serial_number) != self.serial:
                raise RuntimeError("实际相机与请求序列号不一致")
            saved_settings = enable_color_auto(device, rs)
            automatic_color = {name: any(name in values for _, values in saved_settings)
                               for name in ("enable_auto_exposure", "enable_auto_white_balance")}
            scale = float(device.first_depth_sensor().get_depth_scale())
            if not math.isfinite(scale) or scale <= 0:
                raise RuntimeError("相机深度单位无效")
            align = rs.align(rs.stream.color)
            last_good = time.monotonic()
            complete_frames, last_preview, preview_error_at = 0, 0., None
            while not self.stop_event.is_set():
                ok, frames = pipeline.try_wait_for_frames(200)
                if not ok:
                    if time.monotonic() - last_good > 5:
                        raise RuntimeError("连续 5 秒未收到 RGB-D；相机已停止，不自动重连")
                    continue
                aligned = align.process(frames)
                color, depth = aligned.get_color_frame(), aligned.get_depth_frame()
                if not color or not depth:
                    continue
                rgb = np.asanyarray(color.get_data()).copy()
                depth_m = np.asanyarray(depth.get_data()).astype(np.float32) * scale
                if rgb.shape != (HEIGHT, WIDTH, 3) or depth_m.shape != (HEIGHT, WIDTH):
                    raise RuntimeError("相机 RGB/对齐深度尺寸不匹配")
                self.sequence += 1
                complete_frames += 1
                last_good = time.monotonic()
                if complete_frames < 30:
                    continue
                meta = dict(serial=self.serial, frame_id=self.sequence,
                            color_frame_number=int(color.get_frame_number()), depth_frame_number=int(depth.get_frame_number()),
                            color_timestamp_ms=float(color.get_timestamp()), depth_timestamp_ms=float(depth.get_timestamp()),
                            color_timestamp_domain=str(color.get_frame_timestamp_domain()),
                            depth_timestamp_domain=str(depth.get_frame_timestamp_domain()),
                            received_monotonic_s=last_good, time_unix_s=time.time(),
                            resolution=[WIDTH, HEIGHT], depth_units="m", aligned_to="color",
                            warmup_frames=complete_frames, automatic_color=automatic_color,
                            depth_scale_m_per_unit=scale,
                            color_intrinsics=intrinsic_dict(color.profile.as_video_stream_profile().intrinsics),
                            intrinsics=intrinsic_dict(depth.profile.as_video_stream_profile().intrinsics))
                with self.lock:
                    self.latest = (rgb, depth_m, meta)
                if self.on_frame and last_good - last_preview >= .2:
                    last_preview = last_good
                    try:
                        self.on_frame(rgb, meta)
                    except OSError as exc:
                        # Windows readers can briefly deny atomic replacement.
                        # A dropped preview must not stop RGB-D acquisition.
                        if preview_error_at is None or last_good - preview_error_at >= 5:
                            preview_error_at = last_good
                            try:
                                print(f"Preview publication skipped; RGB-D capture continues: {exc}",
                                      file=sys.stderr, flush=True)
                            except OSError:
                                pass
                self.ready_event.set()
        except Exception as exc:
            self.error = str(exc)
        finally:
            try:
                restore_color_settings(saved_settings)
            except Exception as exc:
                self.error = self.error or f"相机原设置恢复失败：{exc}"
            if started:
                try:
                    pipeline.stop()
                except Exception as exc:
                    self.error = self.error or str(exc)
            self.ready_event.set()

    def stop(self):
        self.stop_event.set()
        if self.thread:
            self.thread.join(timeout=7)
            if self.thread.is_alive():
                raise RuntimeError("相机释放尚未完成，不能再次打开")
        return self.status()

    def status(self):
        with self.lock:
            meta = copy.deepcopy(self.latest[2]) if self.latest else None
        running = bool(self.thread and self.thread.is_alive() and not self.stop_event.is_set())
        age = time.monotonic() - meta["received_monotonic_s"] if meta else None
        return dict(running=running, fresh=bool(running and age is not None and age <= 1),
                    serial=self.serial or None, frame_age_s=age, meta=meta, error=self.error)

    def frame(self, after=None):
        deadline = time.monotonic() + 2
        while True:
            if not self.status()["fresh"]:
                raise RuntimeError("相机未打开或实时帧已过期")
            with self.lock:
                rgb, depth, meta = self.latest
                if after is None or meta["received_monotonic_s"] >= after:
                    return rgb.copy(), depth.copy(), copy.deepcopy(meta)
            if time.monotonic() >= deadline:
                raise RuntimeError("未收到请求之后的新 RGB-D 帧")
            self.stop_event.wait(.005)


def sample_indices(indices, count):
    if len(indices) <= count:
        return indices
    return indices[np.linspace(0, len(indices) - 1, count, dtype=np.int64)]


def display_indices(indices, count, seed):
    """Display only: avoid raster-aligned stripes without changing RGB-D input."""
    if count <= 0:
        return np.empty(0, np.int64)
    if len(indices) <= count:
        return indices
    return np.random.default_rng(seed).choice(indices, count, replace=False)


def deproject(depth, indices, intrinsics):
    y, x = np.divmod(indices, depth.shape[1])
    z = depth.reshape(-1)[indices].astype(np.float32)
    if not np.any(np.asarray(intrinsics.get("coeffs", [0] * 5))):
        return np.column_stack(((x - intrinsics["ppx"]) / intrinsics["fx"] * z,
                                (y - intrinsics["ppy"]) / intrinsics["fy"] * z, z)).astype(np.float32)
    rs = load_realsense()
    intr = rs.intrinsics()
    for key in ("width", "height", "fx", "fy", "ppx", "ppy", "coeffs"):
        setattr(intr, key, intrinsics[key])
    intr.model = getattr(rs.distortion, intrinsics["model"].split(".")[-1])
    return np.asarray([rs.rs2_deproject_pixel_to_point(intr, [float(a), float(b)], float(c))
                       for a, b, c in zip(x, y, z)], dtype=np.float32)


def mask_stats(mask, depth, intrinsics):
    y, x = np.nonzero(mask)
    valid = mask & np.isfinite(depth) & (depth > 0)
    indices = np.flatnonzero(valid)
    result = dict(area_px=int(mask.sum()), bbox_xyxy=[int(x.min()), int(y.min()), int(x.max()) + 1, int(y.max()) + 1]
                  if len(x) else None, valid_depth_pixels=int(len(indices)),
                  valid_depth_ratio=float(len(indices) / max(1, len(x))), depth_median_m=None,
                  centroid_camera_m=None, extent_camera_m=None)
    if len(indices):
        result["depth_median_m"] = float(np.median(depth.reshape(-1)[indices]))
        xyz = deproject(depth, sample_indices(indices, 15000), intrinsics)
        result["centroid_camera_m"] = xyz.mean(axis=0).tolist()
        result["extent_camera_m"] = (np.quantile(xyz, .95, axis=0) - np.quantile(xyz, .05, axis=0)).tolist()
    return result


class SAM:
    def __init__(self):
        self.model = self.predictor = self.torch = None
        self.key = None
        self.device = None

    def load(self):
        if self.model is not None:
            return
        if not WEIGHTS.is_file():
            raise RuntimeError(f"SAM2.1 Small 权重不存在：{WEIGHTS}")
        sys.path.insert(0, str(PROJECT / "third_party/sam2-main"))
        import torch
        from sam2.build_sam import build_sam2
        from sam2.sam2_image_predictor import SAM2ImagePredictor
        torch.set_num_threads(2)
        self.torch, self.device = torch, "cuda" if torch.cuda.is_available() else "cpu"
        self.model = build_sam2(MODEL_CONFIG, str(WEIGHTS), device=self.device, apply_postprocessing=False)
        self.predictor = SAM2ImagePredictor(self.model)

    def precision(self):
        return self.torch.autocast("cuda", dtype=self.torch.bfloat16) if self.device == "cuda" else nullcontext()

    def automatic(self, rgb, points_per_side):
        self.load()
        from sam2.automatic_mask_generator import SAM2AutomaticMaskGenerator
        with self.torch.inference_mode(), self.precision():
            generator = SAM2AutomaticMaskGenerator(self.model, points_per_side=points_per_side,
                points_per_batch=16, pred_iou_thresh=.8, stability_score_thresh=.92, crop_n_layers=0)
            records = generator.generate(rgb)
        self.key = None
        return records

    def prompt(self, rgb, key, points, box, prior=None):
        self.load()
        coords = np.asarray([p[:2] for p in points], dtype=np.float32) if points else None
        labels = np.asarray([p[2] for p in points], dtype=np.int32) if points else None
        with self.torch.inference_mode(), self.precision():
            if self.key != key:
                self.predictor.set_image(rgb)
                self.key = key
            masks, scores, logits = self.predictor.predict(point_coords=coords, point_labels=labels,
                box=np.asarray(box, np.float32) if box is not None else None,
                mask_input=prior, multimask_output=prior is None)
        best = int(np.argmax(scores))
        return masks[best].astype(bool), float(scores[best]), logits[best:best + 1]


class Worker:
    def __init__(self, root, camera=None, sam=None):
        self.root = Path(root).resolve()
        self.root.mkdir(parents=True, exist_ok=True)
        self.live_meta = None
        self.camera, self.sam = camera or Camera(on_frame=self.publish_live), sam or SAM()
        self.captures = {}

    def path(self, name):
        result = (self.root / name).resolve()
        if not result.is_relative_to(self.root) or result == self.root:
            raise ValueError("文件路径必须位于当前视觉会话内")
        return result

    def json_file(self, name, value):
        self.write_atomic(name, json.dumps(value, ensure_ascii=False, allow_nan=False).encode("utf-8"))
        return name

    def write_atomic(self, name, data):
        destination = self.path(name)
        temporary = self.path(name + "." + uuid.uuid4().hex + ".new")
        try:
            temporary.write_bytes(data)
            os.replace(temporary, destination)
        finally:
            temporary.unlink(missing_ok=True)

    def image(self, name, rgb):
        ok, data = cv2.imencode(".jpg", cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 88])
        if not ok:
            raise RuntimeError("JPEG 编码失败")
        self.write_atomic(name, data.tobytes())
        return name

    def publish_live(self, rgb, meta):
        self.image("live.jpg", rgb)
        self.json_file("live.json", dict(image="live.jpg", frame_id=meta["frame_id"], meta=meta))
        self.live_meta = copy.deepcopy(meta)

    def capture(self):
        # The service samples robot q before and after this request. Never bind
        # that pose bracket to an older cached camera frame.
        requested = time.monotonic()
        rgb, depth, meta = self.camera.frame(after=requested)
        meta["capture_requested_monotonic_s"] = requested
        cid = uuid.uuid4().hex[:16]
        self.path(cid).mkdir()
        np.save(self.path(f"{cid}/rgb.npy"), rgb, allow_pickle=False)
        np.save(self.path(f"{cid}/depth.npy"), depth, allow_pickle=False)
        meta["capture_id"] = cid
        self.json_file(f"{cid}/meta.json", meta)
        self.image(f"{cid}/rgb.jpg", rgb)
        self.captures[cid] = dict(meta=meta, targets={}, selected=None, next_target=1)
        return dict(capture_id=cid, frame_id=meta["frame_id"], rgb=f"{cid}/rgb.npy", depth=f"{cid}/depth.npy",
                    image=f"{cid}/rgb.jpg", meta_path=f"{cid}/meta.json", meta=meta, targets=[])

    def get(self, command):
        cid = command.get("capture_id")
        if not isinstance(cid, str) or cid not in self.captures:
            raise ValueError("冻结帧不存在或不属于本次视觉会话")
        return cid, self.captures[cid]

    def arrays(self, cid):
        return (np.load(self.path(f"{cid}/rgb.npy"), allow_pickle=False),
                np.load(self.path(f"{cid}/depth.npy"), allow_pickle=False))

    def target(self, record, tid=None):
        tid = record["selected"] if tid is None else tid
        if type(tid) is not int or tid not in record["targets"]:
            raise ValueError("请先选择有效目标")
        return record["targets"][tid]

    def store_target(self, cid, record, mask, score, source, tid=None, logits=None):
        _, depth = self.arrays(cid)
        if mask.shape != depth.shape or not mask.any() or not math.isfinite(score):
            raise ValueError("分割没有产生有效目标")
        if tid is None:
            tid = record["next_target"]
            record["next_target"] += 1
        name = f"{cid}/mask-{tid}.npy"
        np.save(self.path(name), mask.astype(bool), allow_pickle=False)
        info = dict(id=tid, mask=name, score=score, source=source,
                    **mask_stats(mask, depth, record["meta"]["intrinsics"]))
        if logits is not None:
            info["logits"] = f"{cid}/logits-{tid}.npy"
            np.save(self.path(info["logits"]), logits, allow_pickle=False)
        record["targets"][tid] = info
        return info

    def result(self, cid, record):
        rgb, _ = self.arrays(cid)
        overlay = rgb.copy()
        for tid, target in record["targets"].items():
            mask = np.load(self.path(target["mask"]), allow_pickle=False)
            color = np.array([40, 255, 90] if tid == record["selected"] else
                             [60 + tid * 67 % 180, 60 + tid * 107 % 180, 60 + tid * 137 % 180])
            overlay[mask] = (overlay[mask] * .58 + color * .42).astype(np.uint8)
            contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(overlay, contours, -1, tuple(int(c) for c in color), 2)
            box = target["bbox_xyxy"]
            cv2.putText(overlay, str(tid), (box[0], max(16, box[1])), cv2.FONT_HERSHEY_SIMPLEX, .6,
                        (255, 255, 255), 2, cv2.LINE_AA)
        selected = record["targets"].get(record["selected"])
        result = dict(capture_id=cid, frame_id=record["meta"]["frame_id"], targets=list(record["targets"].values()),
                      selected=record["selected"], target=selected,
                      mask=selected["mask"] if selected else None, overlay=self.image(f"{cid}/overlay.jpg", overlay))
        self.json_file(f"{cid}/targets.json", result)
        return result

    def dispatch(self, command):
        if not isinstance(command, dict):
            raise ValueError("命令必须是 JSON 对象")
        op = command.get("cmd")
        if op == "status":
            return dict(camera=self.camera.status(), model_loaded=self.sam.model is not None,
                        model="SAM2.1 Small", device=self.sam.device, captures=list(self.captures))
        if op == "start_camera":
            return self.camera.start(command.get("serial"))
        if op in ("stop_camera", "shutdown"):
            return self.camera.stop()
        if op == "live":
            self.camera.frame()
            # Only the capture thread writes live files. A request during the
            # first publication retries later rather than becoming a writer.
            meta = copy.deepcopy(self.live_meta)
            if meta is None:
                raise RuntimeError("实时预览尚未生成，请稍后重试")
            return dict(image="live.jpg", meta=meta, frame_id=meta["frame_id"])
        if op == "capture":
            return self.capture()
        if op not in {"segment_auto", "prompt", "select", "merge", "cloud", "export", "verify"}:
            raise ValueError("不支持的视觉命令")
        cid, record = self.get(command)
        rgb, depth = self.arrays(cid)
        if op == "segment_auto":
            count = command.get("points_per_side", 16)
            if type(count) is not int or count not in (8, 16, 24, 32):
                raise ValueError("自动采样密度只能为 8、16、24 或 32")
            masks = self.sam.automatic(rgb, count)
            record["targets"], record["selected"] = {}, None
            for item in sorted(masks, key=lambda m: m["area"], reverse=True):
                self.store_target(cid, record, item["segmentation"], float(item["predicted_iou"]), "automatic")
            return self.result(cid, record)
        if op == "merge":
            ids=command.get("target_ids")
            if not isinstance(ids,list) or any(type(i) is not int for i in ids) or len(set(ids))<2:
                raise ValueError("请至少选择两个不同目标")
            parts=[self.target(record,i) for i in dict.fromkeys(ids)]
            merged=np.zeros_like(depth,dtype=bool)
            for part in parts:
                merged |= np.load(self.path(part["mask"]),allow_pickle=False).astype(bool)
            info=self.store_target(cid,record,merged,min(t["score"] for t in parts),"merge")
            info["merged_from"]=[t["id"] for t in parts]
            record["selected"]=info["id"]
            return self.result(cid,record)
        if op == "prompt":
            points, box = command.get("points", []), command.get("box")
            if not isinstance(points, list) or len(points) > 256:
                raise ValueError("最多提供 256 个正负提示点")
            normalized = []
            for p in points:
                if isinstance(p, dict):
                    p = [p.get("x"), p.get("y"), p.get("label")]
                if not isinstance(p, (list, tuple)) or len(p) != 3:
                    raise ValueError("提示点格式应为 [x,y,label]")
                x, y, label = p
                if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y)) or not (0 <= x < WIDTH and 0 <= y < HEIGHT) or type(label) is not int or label not in (0, 1):
                    raise ValueError("提示点超出图像或正负标签无效")
                normalized.append([x, y, label])
            if box is not None:
                if not isinstance(box, list) or len(box) != 4 or not all(type(v) in (int, float) and math.isfinite(v) for v in box) or not (0 <= box[0] < box[2] <= WIDTH and 0 <= box[1] < box[3] <= HEIGHT):
                    raise ValueError("框选坐标无效")
            if not normalized and box is None:
                raise ValueError("至少提供一个提示点或框选")
            tid, prior = command.get("target_id"), None
            if tid is not None:
                target = self.target(record, tid)
                if target.get("logits"):
                    prior = np.load(self.path(target["logits"]), allow_pickle=False)
                else:
                    mask = np.load(self.path(target["mask"]), allow_pickle=False).astype(np.float32)
                    prior = (cv2.resize(mask, (256, 256), interpolation=cv2.INTER_LINEAR) * 16 - 8)[None]
            mask, score, logits = self.sam.prompt(rgb, cid, normalized, box, prior)
            info = self.store_target(cid, record, mask, score, "prompt", tid, logits)
            info["points"], info["box"] = normalized, box
            record["selected"] = info["id"]
            return self.result(cid, record)
        if op == "select":
            tid = command.get("target_id")
            if tid is None:
                x, y = command.get("x"), command.get("y")
                if not all(type(v) in (int, float) and math.isfinite(v) for v in (x, y)) or not (0 <= x < WIDTH and 0 <= y < HEIGHT):
                    raise ValueError("目标选择点超出图像")
                hits = [t for t in record["targets"].values()
                        if np.load(self.path(t["mask"]), allow_pickle=False)[int(y), int(x)]]
                if not hits:
                    raise ValueError("此像素不属于已有掩膜，可添加正提示点")
                tid = min(hits, key=lambda t: t["area_px"])["id"]
            record["selected"] = self.target(record, tid)["id"]
            return self.result(cid, record)
        target = self.target(record, command.get("target_id")) if op != "cloud" or command.get("target_id") is not None or record["selected"] is not None else None
        mask = np.load(self.path(target["mask"]), allow_pickle=False) if target else np.zeros(depth.shape, bool)
        if op == "cloud":
            maximum = command.get("max_points", CLOUD_DISPLAY_MAX_POINTS)
            if type(maximum) is not int or not 1 <= maximum <= CLOUD_DISPLAY_MAX_POINTS:
                raise ValueError(f"点云点数应为 1 到 {CLOUD_DISPLAY_MAX_POINTS}")
            valid = np.isfinite(depth) & (depth > 0)
            foreground_indices = np.flatnonzero(valid & mask)
            background_indices = np.flatnonzero(valid & ~mask)
            foreground_count = min(len(foreground_indices), max(1, maximum // 3))
            background_count = min(len(background_indices), maximum - foreground_count)
            foreground_count = min(len(foreground_indices), maximum - background_count)
            chosen = display_indices(foreground_indices, foreground_count, 20261223)
            background = display_indices(background_indices, background_count, 20261224)
            indices = np.sort(np.concatenate((chosen, background)))
            xyz = deproject(depth, indices, record["meta"]["intrinsics"])
            cloud = dict(xyz=xyz.tolist(), rgb=rgb.reshape(-1, 3)[indices].tolist(), target=mask.reshape(-1)[indices].tolist(),
                         capture_id=cid, frame_id=record["meta"]["frame_id"], units="m", coordinates="camera")
            return dict(path=self.json_file(f"{cid}/cloud.json", cloud), count=len(indices), target_id=target["id"] if target else None)
        if op == "export":
            joints = command.get("q_rad")
            if not isinstance(joints, list) or len(joints) != 6 or not all(type(v) in (int, float) and math.isfinite(v) for v in joints):
                raise ValueError("导出需要六个有限弧度关节角")
            intr = record["meta"]["intrinsics"]
            name = f"{cid}/grasp-input.npz"
            np.savez_compressed(self.path(name), rgb=rgb, depth_m=depth, mask=mask,
                intrinsics=np.array([intr[k] for k in ("fx", "fy", "ppx", "ppy")], np.float64), q_rad=np.asarray(joints, np.float64))
            return dict(path=name, frame_id=record["meta"]["frame_id"], target_id=target["id"], mask=target["mask"])
        if op == "verify":
            live_rgb, live_depth, meta = self.camera.frame(after=time.monotonic())
            if meta["serial"] != record["meta"]["serial"] or meta["intrinsics"] != record["meta"]["intrinsics"]:
                raise ValueError("相机或内参已变化，必须重新采集")
            valid = mask & np.isfinite(depth) & (depth > 0) & np.isfinite(live_depth) & (live_depth > 0)
            count = int(valid.sum())
            enough = count >= 50 and count / max(1, int(mask.sum())) >= .5
            difference = float(np.median(live_depth[valid]) - np.median(depth[valid])) if count else None
            fraction = float((np.abs(live_depth[valid] - depth[valid]) > .01).mean()) if count else None
            rgb_fraction = float((np.abs(live_rgb[mask].astype(float) - rgb[mask]).mean(axis=1) > 30).mean())
            changed = not enough or abs(difference) > .01 or fraction > .2 or rgb_fraction > .3
            return dict(capture_id=cid, target_id=target["id"], frame_id=record["meta"]["frame_id"],
                        current_frame_id=meta["frame_id"], current_meta=meta, moved=bool(changed), sufficient_depth=enough,
                        depth_median_delta_m=difference, depth_changed_fraction=fraction, rgb_changed_fraction=rgb_fraction,
                        method="same_pixel_depth_and_rgb_difference", note="同像素变化检查，不是物体身份或机器人位姿核验")
        raise AssertionError(op)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", required=True)
    args = parser.parse_args()
    protocol = sys.stdout
    sys.stdout = sys.stderr  # Keep third-party model diagnostics off the protocol.
    worker = Worker(args.root)
    try:
        for line in sys.stdin:
            request = None
            try:
                if len(line) > 1024 * 1024:
                    raise ValueError("命令过长")
                request = json.loads(line, parse_constant=lambda value: (_ for _ in ()).throw(ValueError("非有限 JSON 数值")))
                result = worker.dispatch(request)
                reply = dict(id=request.get("id"), ok=True, result=result)
            except Exception as exc:
                reply = dict(id=request.get("id") if isinstance(request, dict) else None, ok=False, error=str(exc))
            protocol.write(json.dumps(reply, ensure_ascii=True, allow_nan=False) + "\n")
            protocol.flush()
            if isinstance(request, dict) and request.get("cmd") == "shutdown":
                break
    finally:
        worker.camera.stop()


if __name__ == "__main__":
    main()
