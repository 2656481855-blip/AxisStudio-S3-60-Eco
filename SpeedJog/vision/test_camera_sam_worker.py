"""Offline RGB-D geometry/protocol tests; no camera/model/device is opened."""
import copy
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import numpy as np

import camera_sam_worker as worker_module
from camera_sam_worker import CLOUD_DISPLAY_MAX_POINTS, Camera, HEIGHT, WIDTH, Worker, enable_color_auto, restore_color_settings


class FakeCamera:
    def __init__(self):
        self.rgb = np.zeros((HEIGHT, WIDTH, 3), np.uint8)
        self.rgb[:, :, 0] = 200
        self.depth = np.full((HEIGHT, WIDTH), .3, np.float32)
        self.meta = dict(serial="offline", frame_id=1, depth_units="m", depth_scale_m_per_unit=.002,
                         intrinsics=dict(width=WIDTH, height=HEIGHT, fx=600., fy=600., ppx=320., ppy=240.,
                                         model="distortion.none", coeffs=[0.] * 5))

    def frame(self, after=None):
        meta = copy.deepcopy(self.meta)
        meta["received_monotonic_s"] = after if after is not None else 0
        return self.rgb.copy(), self.depth.copy(), meta

    def status(self):
        return {"running": False, "fresh": False}

    def stop(self):
        return self.status()


class FakeSAM:
    model = None
    device = None

    def automatic(self, rgb, count):
        assert count == 16
        large = np.zeros(rgb.shape[:2], bool)
        small = large.copy()
        large[150:350, 200:400] = True
        small[220:260, 300:340] = True
        return [{"segmentation": m, "area": int(m.sum()), "predicted_iou": .9} for m in (large, small)]

    def prompt(self, rgb, key, points, box, prior):
        assert points == [[320, 240, 1], [305, 225, 0]]
        assert prior is not None and prior.shape == (1, 256, 256)
        mask = np.zeros(rgb.shape[:2], bool)
        mask[230:250, 310:330] = True
        return mask, .97, np.zeros((1, 256, 256), np.float32)


class WorkerTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.camera = FakeCamera()
        self.worker = Worker(self.temp.name, self.camera, FakeSAM())
        self.capture = self.worker.dispatch({"cmd": "capture"})
        self.cid = self.capture["capture_id"]

    def tearDown(self):
        self.temp.cleanup()

    def command(self, op, **kwargs):
        return self.worker.dispatch(dict(cmd=op, capture_id=self.cid, **kwargs))

    def test_merge_keeps_originals_and_updates_selected_mask(self):
        initial=self.command('segment_auto')
        a,b=initial['targets']
        path=self.worker.path(b['mask'])
        extra=np.load(path)
        extra[:10,:10]=True
        np.save(path,extra)
        result=self.command('merge',target_ids=[a['id'],b['id']])
        self.assertEqual(len(result['targets']),3)
        self.assertEqual(result['selected'],result['targets'][2]['id'])
        self.assertEqual(result['target']['area_px'],a['area_px']+100)
        np.testing.assert_array_equal(np.load(path),extra)
        with self.assertRaises(ValueError):self.command('merge',target_ids=[1,1])
        with self.assertRaises(ValueError):self.command('merge',target_ids=[1,9999])

    def test_snapshot_mask_selection_and_refinement(self):
        self.assertGreater(self.capture["meta"]["capture_requested_monotonic_s"], 0)
        self.assertGreaterEqual(self.capture["meta"]["received_monotonic_s"],
                                self.capture["meta"]["capture_requested_monotonic_s"])
        self.camera.depth.fill(1)
        frozen = np.load(self.worker.path(self.capture["depth"]), allow_pickle=False)
        self.assertAlmostEqual(float(np.median(frozen)), .3)
        self.assertEqual(self.capture["meta"]["depth_scale_m_per_unit"], .002)
        found = self.command("segment_auto")
        self.assertEqual(len(found["targets"]), 2)
        selected = self.command("select", x=320, y=240)
        self.assertEqual(selected["target"]["area_px"], 1600)
        self.assertAlmostEqual(selected["target"]["depth_median_m"], .3)
        revised = self.command("prompt", target_id=selected["selected"],
                               points=[{"x": 320, "y": 240, "label": 1}, {"x": 305, "y": 225, "label": 0}])
        self.assertEqual(revised["selected"], selected["selected"])
        self.assertEqual(revised["target"]["area_px"], 400)
        self.assertEqual(len(revised["targets"]), 2)
        self.assertTrue(self.worker.path(revised["mask"]).is_file())

    def test_cloud_export_and_change_detection(self):
        self.command("segment_auto")
        selected = self.command("select", x=320, y=240)
        cloud_file = self.command("cloud", max_points=2000)["path"]
        cloud = json.loads(self.worker.path(cloud_file).read_text(encoding="utf-8"))
        self.assertLessEqual(len(cloud["xyz"]), 2000)
        self.assertEqual(len(cloud["xyz"]), len(cloud["rgb"]))
        self.assertTrue(any(cloud["target"]) and not all(cloud["target"]))
        self.assertTrue(all(abs(p[2] - .3) < 1e-5 for p in cloud["xyz"]))
        exported = self.command("export", q_rad=[0.] * 6)
        with np.load(self.worker.path(exported["path"]), allow_pickle=False) as data:
            self.assertEqual(set(data.files), {"rgb", "depth_m", "mask", "intrinsics", "q_rad"})
            np.testing.assert_equal(data["intrinsics"], [600, 600, 320, 240])
            self.assertEqual(data["mask"].sum(), selected["target"]["area_px"])
        self.assertFalse(self.command("verify")["moved"])
        self.camera.depth[220:260, 300:340] += .04
        self.assertTrue(self.command("verify")["moved"])
        self.camera.depth.fill(0)
        verified = self.command("verify")
        self.assertTrue(verified["moved"])
        self.assertFalse(verified["sufficient_depth"])

    def test_reject_invalid_paths_inputs_and_unknown_commands(self):
        for command in ({"cmd": "exec", "path": "anything"}, {"cmd": "cloud", "capture_id": "../escape"},
                        {"cmd": "prompt", "capture_id": self.cid, "points": [[-1, 0, 1]]},
                        {"cmd": "cloud", "capture_id": self.cid, "max_points": CLOUD_DISPLAY_MAX_POINTS + 1},
                        {"cmd": "segment_auto", "capture_id": self.cid, "points_per_side": 300}):
            with self.assertRaises(ValueError):
                self.worker.dispatch(command)
        with self.assertRaises(ValueError):
            self.worker.path("../outside.npy")
        self.command("segment_auto")
        self.command("select", x=320, y=240)
        with self.assertRaises(ValueError):
            self.command("export", q_rad=[float("nan")] * 6)
        with self.assertRaises(ValueError):
            self.command("select", target_id="../mask")

    def test_display_cloud_is_dense_deterministic_and_covers_columns_without_stripes(self):
        result = self.command("cloud")
        self.assertEqual(result["count"], 150000)
        cloud = json.loads(self.worker.path(result["path"]).read_text(encoding="utf-8"))
        xyz = np.asarray(cloud["xyz"])
        x = np.rint(xyz[:, 0] / xyz[:, 2] * 600 + 320).astype(int)
        y = np.rint(xyz[:, 1] / xyz[:, 2] * 600 + 240).astype(int)
        self.assertEqual(len(np.unique(y * WIDTH + x)), CLOUD_DISPLAY_MAX_POINTS)
        self.assertTrue(((x >= 0) & (x < WIDTH) & (y >= 0) & (y < HEIGHT)).all())
        # Check column coverage relative to the current display budget.
        columns = np.bincount(x, minlength=WIDTH)
        self.assertGreater(int(columns.min()), columns.mean()*.5)
        self.assertLess(int(columns.max()), columns.mean()*1.5)
        self.assertFalse(any(cloud["target"]))
        repeat = self.command("cloud")
        self.assertEqual(json.loads(self.worker.path(repeat["path"]).read_text(encoding="utf-8")), cloud)

    def test_display_target_priority_and_color_geometry_alignment_leave_export_unchanged(self):
        y, x = np.indices((HEIGHT, WIDTH))
        self.camera.rgb = np.stack((x % 256, y % 256, x // 256 + y // 256), axis=2).astype(np.uint8)
        self.camera.depth = (.25 + x / 10000 + y / 20000).astype(np.float32)
        self.camera.depth[::16, ::16] = 0
        self.camera.depth[1, 1] = np.nan
        self.capture = self.worker.dispatch({"cmd": "capture"})
        self.cid = self.capture["capture_id"]
        self.command("segment_auto")
        selected = self.command("select", x=250, y=200)
        original = {name: self.worker.path(name).read_bytes()
                    for name in (self.capture["rgb"], self.capture["depth"], selected["mask"])}
        before_file = self.command("export", q_rad=[0., .1, .2, .3, .4, .5])["path"]
        with np.load(self.worker.path(before_file), allow_pickle=False) as exported:
            before = {key: exported[key].copy() for key in exported.files}
        result = self.command("cloud")
        cloud = json.loads(self.worker.path(result["path"]).read_text(encoding="utf-8"))
        xyz = np.asarray(cloud["xyz"])
        px = np.rint(xyz[:, 0] / xyz[:, 2] * 600 + 320).astype(int)
        py = np.rint(xyz[:, 1] / xyz[:, 2] * 600 + 240).astype(int)
        self.assertEqual(len(xyz), CLOUD_DISPLAY_MAX_POINTS)
        np.testing.assert_array_equal(np.asarray(cloud["rgb"]), self.camera.rgb[py, px])
        np.testing.assert_allclose(xyz[:, 2], self.camera.depth[py, px], rtol=0, atol=1e-7)
        target = np.load(self.worker.path(selected["mask"]), allow_pickle=False)
        np.testing.assert_array_equal(np.asarray(cloud["target"]), target[py, px])
        self.assertEqual(sum(cloud["target"]), int(np.count_nonzero(target & (self.camera.depth>0))))
        self.assertTrue(np.isfinite(xyz).all() and (xyz[:, 2] > 0).all())
        self.assertEqual(self.command("cloud", max_points=1)["count"], 1)
        for name, contents in original.items():
            self.assertEqual(self.worker.path(name).read_bytes(), contents)
        after_file = self.command("export", q_rad=[0., .1, .2, .3, .4, .5])["path"]
        with np.load(self.worker.path(after_file), allow_pickle=False) as exported:
            for key in before:
                np.testing.assert_equal(exported[key], before[key])
        self.assertEqual(before["rgb"].shape, (HEIGHT, WIDTH, 3))
        self.assertEqual(before["depth_m"].shape, (HEIGHT, WIDTH))

    def test_display_cloud_uses_remaining_budget_for_target_when_background_is_small(self):
        self.command("segment_auto")
        selected = self.command("select", x=250, y=200)
        mask = np.ones((HEIGHT, WIDTH), bool)
        mask[0, :100] = False
        np.save(self.worker.path(selected["mask"]), mask, allow_pickle=False)
        result = self.command("cloud", max_points=2000)
        cloud = json.loads(self.worker.path(result["path"]).read_text(encoding="utf-8"))
        self.assertEqual(result["count"], 2000)
        self.assertEqual(sum(cloud["target"]), 1900)

    def test_live_atomic_files(self):
        rgb, _, meta = self.camera.frame()
        self.worker.publish_live(rgb, meta)
        first = json.loads(self.worker.path("live.json").read_text(encoding="utf-8"))
        self.assertEqual(first["frame_id"], 1)
        self.assertTrue(self.worker.path("live.jpg").read_bytes().startswith(b"\xff\xd8"))
        meta["frame_id"] = 2
        self.worker.publish_live(rgb, meta)
        self.assertEqual(json.loads(self.worker.path("live.json").read_text(encoding="utf-8"))["frame_id"], 2)
        self.assertEqual(list(Path(self.temp.name).glob("*.new")), [])

    def test_live_requests_do_not_write_and_failed_replace_preserves_last_publication(self):
        with patch.object(self.worker, "publish_live") as publish:
            with self.assertRaisesRegex(RuntimeError, "实时预览尚未生成"):
                self.worker.dispatch({"cmd": "live"})
            publish.assert_not_called()
        rgb, _, meta = self.camera.frame()
        self.worker.publish_live(rgb, meta)
        meta["frame_id"] = 2
        with patch.object(worker_module.os, "replace", side_effect=PermissionError("reader holds JPEG")):
            with self.assertRaises(PermissionError):
                self.worker.publish_live(rgb, meta)
        self.assertEqual(list(Path(self.temp.name).glob("*.new")), [])
        with patch.object(self.worker, "publish_live") as publish:
            result = self.worker.dispatch({"cmd": "live"})
            publish.assert_not_called()
        self.assertEqual(result["frame_id"], 1)
        self.assertEqual(result["meta"]["frame_id"], 1)

    def test_auto_exposure_and_white_balance_restore(self):
        names = ("enable_auto_exposure", "enable_auto_white_balance", "exposure", "gain", "white_balance")
        rs = SimpleNamespace(stream=SimpleNamespace(color="color"), option=SimpleNamespace(**{n: n for n in names}))
        for automatic in (0., 1.):
            values = dict(zip(names, (automatic, automatic, 300., 16., 4500.)))
            original = values.copy()
            sensor = SimpleNamespace(get_stream_profiles=lambda: [SimpleNamespace(stream_type=lambda: "color")],
                supports=lambda key: True, is_option_read_only=lambda key: False,
                get_option=lambda key: values[key], set_option=lambda key, value: values.__setitem__(key, value))
            device = SimpleNamespace(query_sensors=lambda: [sensor])
            saved = enable_color_auto(device, rs)
            self.assertEqual(values["enable_auto_exposure"], 1)
            self.assertEqual(values["enable_auto_white_balance"], 1)
            values.update(exposure=2000., gain=30., white_balance=6000.)
            restore_color_settings(saved)
            self.assertEqual(values["enable_auto_exposure"], automatic)
            self.assertEqual(values["enable_auto_white_balance"], automatic)
            if not automatic:
                self.assertEqual(values, original)


class CameraPreviewTest(unittest.TestCase):
    def run_fake_capture(self, acquisition_error_at=None):
        camera = Camera()
        camera.serial = "offline"
        now, frame_number, attempts = [100.], [0], []
        intr = SimpleNamespace(width=WIDTH, height=HEIGHT, fx=600., fy=600., ppx=320., ppy=240.,
                               model="distortion.none", coeffs=[0.] * 5)
        def frame(depth=False):
            return SimpleNamespace(get_data=lambda: np.ones((HEIGHT, WIDTH), np.uint16) if depth else
                                   np.zeros((HEIGHT, WIDTH, 3), np.uint8),
                get_frame_number=lambda: frame_number[0], get_timestamp=lambda: now[0] * 1000,
                get_frame_timestamp_domain=lambda: "hardware_clock",
                profile=SimpleNamespace(as_video_stream_profile=lambda: SimpleNamespace(intrinsics=intr)))
        frames = SimpleNamespace(get_color_frame=lambda: frame(), get_depth_frame=lambda: frame(True))
        device = SimpleNamespace(get_info=lambda _: "offline",
            first_depth_sensor=lambda: SimpleNamespace(get_depth_scale=lambda: .001))
        pipeline = SimpleNamespace(start=lambda _: SimpleNamespace(get_device=lambda: device), stop=Mock())
        def receive(_):
            frame_number[0] += 1
            now[0] += .25
            if frame_number[0] == acquisition_error_at:
                raise PermissionError("RGB-D acquisition failed")
            if frame_number[0] > 60:
                raise AssertionError("fake capture should have stopped")
            return True, frames
        pipeline.try_wait_for_frames = receive
        rs = SimpleNamespace(pipeline=lambda: pipeline,
            config=lambda: SimpleNamespace(enable_device=lambda *_: None, enable_stream=lambda *_: None),
            stream=SimpleNamespace(color="color", depth="depth"), format=SimpleNamespace(rgb8="rgb8", z16="z16"),
            camera_info=SimpleNamespace(serial_number="serial"), align=lambda _: SimpleNamespace(process=lambda f: f))
        def publish(_, meta):
            attempts.append(meta["frame_id"])
            if meta["frame_id"] < 53:
                raise PermissionError("preview file held by reader")
            camera.stop_event.set()
        camera.on_frame = publish
        log = io.StringIO()
        with patch.object(worker_module, "load_realsense", return_value=rs), \
             patch.object(worker_module, "enable_color_auto", return_value=[]), \
             patch.object(worker_module, "restore_color_settings") as restore, \
             patch.object(worker_module.time, "monotonic", side_effect=lambda: now[0]), redirect_stderr(log):
            camera._run()
        pipeline.stop.assert_called_once()
        restore.assert_called_once_with([])
        return camera, attempts, log.getvalue()

    def test_preview_permission_error_does_not_stop_acquisition_and_logs_are_rate_limited(self):
        camera, attempts, log = self.run_fake_capture()
        self.assertEqual(attempts, list(range(30, 54)))
        self.assertEqual(camera.latest[2]["frame_id"], 53)
        self.assertEqual(camera.error, "")
        self.assertTrue(camera.ready_event.is_set())
        self.assertEqual(log.count("Preview publication skipped"), 2)

    def test_real_acquisition_oserror_still_stops_and_records_device_error(self):
        camera, attempts, log = self.run_fake_capture(acquisition_error_at=31)
        self.assertEqual(attempts, [30])
        self.assertEqual(camera.latest[2]["frame_id"], 30)
        self.assertEqual(camera.error, "RGB-D acquisition failed")
        self.assertEqual(log.count("Preview publication skipped"), 1)


if __name__ == "__main__":
    unittest.main()
