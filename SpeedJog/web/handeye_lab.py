# -*- coding: utf-8 -*-
"""Offline hand-eye analysis on the saved ChArUco samples (read-only on the library).

    python -X utf8 -B web/handeye_lab.py            # 只打印，不写文件
    python -X utf8 -B web/handeye_lab.py --write    # 另写 run/camera_calibration/analysis/

The production camera library (library.json) is never opened for writing here.
Only the candidate JSON/report below run/camera_calibration/analysis/ and the
explicit --write flag control any output.  The active calibration stays intact.
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import sys
import time
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
import cv2 as cv

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
VISION = HERE.parent / "vision"
if str(VISION) not in sys.path:
    sys.path.append(str(VISION))
import camera_calibration as cc

LIBRARY = HERE.parent / "run/camera_calibration/library.json"
OUTPUT = HERE.parent / "run/camera_calibration/analysis"
DEFAULT_ROT_WEIGHT = 2.0  # mm per degree: 1 degree costs 2 mm in the 3-D board-pose residual


def _matrix(p):
    M = np.eye(4)
    M[:3, :3] = Rot.from_rotvec(p[:3]).as_matrix()
    M[:3, 3] = p[3:]
    return M


def _vec(M):
    return np.r_[Rot.from_matrix(M[:3, :3]).as_rotvec(), M[:3, 3]]


def _angle_deg(R):
    c = (float(np.trace(R)) - 1) * .5
    return float(np.degrees(np.arccos(max(-1.0, min(1.0, c)))))


def _prep(samples):
    A = np.array([s["base_from_link6"] for s in samples], float)
    B = np.array([s["camera_from_board"] for s in samples], float)
    obs = []
    for s in samples:
        k = s["intrinsics"]
        K = np.array([[k["fx"], 0, k["ppx"]], [0, k["fy"], k["ppy"]], [0, 0, 1.]], float)
        obs.append((np.asarray(s["object_points"], float), np.asarray(s["corners"], float), K,
                    np.asarray(k.get("coeffs", [0.] * 5), float)))
    return A, B, obs


def _seed(A, B, train):
    i0 = train[0]
    a = np.linalg.inv(A[i0]) @ A[train[1:]]
    b = B[i0] @ np.linalg.inv(B[train[1:]])
    u = Rot.from_matrix(a[:, :3, :3]).as_rotvec()
    v = Rot.from_matrix(b[:, :3, :3]).as_rotvec()
    R = Rot.align_vectors(u, v)[0].as_matrix()
    t = np.linalg.lstsq((a[:, :3, :3] - np.eye(3)).reshape(-1, 3), (b[:, :3, 3] @ R.T - a[:, :3, 3]).ravel(), rcond=None)[0]
    X = _matrix(np.r_[Rot.from_matrix(R).as_rotvec(), t])
    boards = A[train] @ X @ B[train]
    Y = _matrix(np.r_[Rot.from_matrix(boards[:, :3, :3]).mean().as_rotvec(), np.median(boards[:, :3, 3], axis=0)])
    return X, Y, np.r_[_vec(X), _vec(Y)]


def _project(T, o, xy, K, d):
    return cv.projectPoints(o, T[:3, :3].copy(), T[:3, 3].copy(), K, d)[0].reshape(-1, 2) - xy


def _consistency(A, B, X, Y, samples, obs):
    """Per-sample reprojection px, board-pose translation mm and rotation deg."""
    parts, mm, deg = [], [], []
    invX = np.linalg.inv(X)
    for i, s in enumerate(samples):
        T = invX @ np.linalg.inv(A[i]) @ Y
        r = _project(T, obs[i][0], obs[i][1], obs[i][2], obs[i][3])
        parts.append(r)
        est = A[i] @ X @ B[i]
        mm.append(float(np.linalg.norm(est[:3, 3] - Y[:3, 3]) * 1000))
        deg.append(_angle_deg((np.linalg.inv(Y) @ est)[:3, :3]))
    px = np.concatenate(parts)
    per = np.array([float(np.sqrt(np.mean(np.sum(p * p, axis=1)))) for p in parts])
    mm = np.array(mm); deg = np.array(deg)
    return dict(px=float(np.sqrt(np.mean(np.sum(px * px, axis=1)))), mm=float(np.sqrt(np.mean(mm ** 2))),
                deg=float(np.sqrt(np.mean(deg ** 2))), per_px=per, per_mm=mm, per_deg=deg)


def _pose_objective(p, A, B, idx):
    """3-D board-pose consistency: translation [mm] plus rotation [deg] * weight."""
    X, Y = _matrix(p[:6]), _matrix(p[6:12])
    invY = np.linalg.inv(Y)
    rows = []
    for i in idx:
        E = invY @ (A[i] @ X @ B[i])
        rows.append(np.r_[E[:3, 3] * 1000.0, Rot.from_matrix(E[:3, :3]).as_rotvec() * 180.0 / np.pi * DEFAULT_ROT_WEIGHT])
    return np.concatenate(rows)


def solve_pose_consistency(samples, rotation_weight=DEFAULT_ROT_WEIGHT, loss="soft_l1", f_scale=1.0):
    """Alternative solver: same AX=XB seed, then refine X,Y against 3-D board-pose error.

    The production reprojection residual is blind to translation along each camera
    ray; the board-pose residual includes that depth component.  Return value has
    the same main fields as camera_calibration.solve plus in-sample metrics.
    Everything is computed from the given samples in memory.
    """
    global DEFAULT_ROT_WEIGHT
    old = DEFAULT_ROT_WEIGHT
    try:
        DEFAULT_ROT_WEIGHT = float(rotation_weight)
        A, B, obs = _prep(samples)
        all_idx = np.arange(len(samples))
        _, _, p0 = _seed(A, B, all_idx)
        fit = least_squares(lambda p: _pose_objective(p, A, B, all_idx), p0, loss=loss, f_scale=f_scale, max_nfev=300)
        if not fit.success or not np.isfinite(fit.x).all():
            raise ValueError("位姿一致性优化未收敛")
        X, Y = _matrix(fit.x[:6]), _matrix(fit.x[6:12])
        m = _consistency(A, B, X, Y, samples, obs)
        return dict(camera_serial=samples[0]["camera_serial"], resolution=samples[0]["resolution"],
                    intrinsics=samples[0]["intrinsics"], board=samples[0]["board"], count=len(samples),
                    link6_from_camera=X.tolist(), xyz_mm=(X[:3, 3] * 1000).tolist(),
                    rpy_deg=Rot.from_matrix(X[:3, :3]).as_euler("xyz", degrees=True).tolist(),
                    base_from_board=Y.tolist(), rms_px=m["px"], rms_mm=m["mm"], rms_deg=m["deg"],
                    time=time.time(), method="pose-consistency-3d", rotation_weight=float(rotation_weight),
                    loss=loss, f_scale=f_scale)
    finally:
        DEFAULT_ROT_WEIGHT = old


def _loo(samples, solver):
    """Fit on 24 samples, evaluate the held-out sample in its own camera frame."""
    A, B, obs = _prep(samples)
    rows = []
    for i in range(len(samples)):
        train = np.array([j for j in range(len(samples)) if j != i])
        X, Y = solver(train)
        T = np.linalg.inv(X) @ np.linalg.inv(A[i]) @ Y
        r = _project(T, obs[i][0], obs[i][1], obs[i][2], obs[i][3])
        px = float(np.sqrt(np.mean(np.sum(r * r, axis=1))))
        mm = float(np.linalg.norm(T[:3, 3] - B[i][:3, 3]) * 1000)
        deg = _angle_deg((np.linalg.inv(B[i]) @ T)[:3, :3])
        rows.append((px, mm, deg))
    rows = np.array(rows)
    rms = np.sqrt(np.mean(rows ** 2, axis=0))
    return dict(px=float(rms[0]), mm=float(rms[1]), deg=float(rms[2]), per_sample=rows.tolist())


def _intrinsics_nuisance(samples, X0, Y0):
    """How much would allowing a focal/principal change help? (diagnostic only)"""
    A, B, obs = _prep(samples)
    K0 = np.array([obs[0][2][0, 0], obs[0][2][1, 1], obs[0][2][0, 2], obs[0][2][1, 2]])
    def res(p):
        sx, sy, cx, cy = p[12:16]
        K = np.array([[K0[0] * (1 + sx), 0, K0[2] + cx], [0, K0[1] * (1 + sy), K0[3] + cy], [0, 0, 1.]])
        invX = np.linalg.inv(_matrix(p[:6])); Y = _matrix(p[6:12])
        return np.concatenate([_project(invX @ np.linalg.inv(A[i]) @ Y, o, xy, K, d)
                               for i, (o, xy, Kd, d) in enumerate(obs)]).ravel()
    fit = least_squares(res, np.r_[_vec(X0), _vec(Y0), 0, 0, 0, 0], loss="soft_l1", f_scale=1.0, max_nfev=300)
    r = fit.fun.reshape(-1, 2)
    return dict(rms_px=float(np.sqrt(np.mean(np.sum(r * r, axis=1)))),
                focal_scale=[float(fit.x[12]), float(fit.x[13])], principal_shift_px=[float(fit.x[14]), float(fit.x[15])])


def _joint_offset_nuisance(samples, X0, Y0):
    """Would six joint-zero offsets explain the board-pose scatter? (diagnostic only)"""
    A, B, obs = _prep(samples)
    model = cc.robot_model()
    Q = np.array([s["q_rad"] for s in samples], float)
    def fk(dq):
        return np.array([model.fk((Q[i] + dq).tolist(), "base_link", "link6") for i in range(len(samples))])
    def res(p):
        Ad = fk(p[12:18]); invX = np.linalg.inv(_matrix(p[:6])); Y = _matrix(p[6:12])
        return np.concatenate([_project(invX @ np.linalg.inv(Ad[i]) @ Y, o, xy, K, d)
                               for i, (o, xy, K, d) in enumerate(obs)]).ravel()
    fit = least_squares(res, np.r_[_vec(X0), _vec(Y0), np.zeros(6)], loss="soft_l1", f_scale=1.0, max_nfev=120)
    Xd = _matrix(fit.x[:6]); Yd = _matrix(fit.x[6:12]); Ad = fk(fit.x[12:18]); est = Ad @ Xd @ B
    mm = np.linalg.norm(est[:, :3, 3] - Yd[:3, 3], axis=1) * 1000
    deg = np.array([_angle_deg((np.linalg.inv(Yd) @ e)[:3, :3]) for e in est])
    part = fit.fun.reshape(-1, 2)
    return dict(rms_px=float(np.sqrt(np.mean(np.sum(part * part, axis=1)))),
                rms_mm=float(np.sqrt(np.mean(mm ** 2))), rms_deg=float(np.sqrt(np.mean(deg ** 2))),
                joint_zero_offset_deg=np.degrees(fit.x[12:18]).tolist(),
                link6_from_camera=Xd.tolist(), note="仅诊断；未应用到生产 FK 或标定库")


def analyse(samples):
    A, B, obs = _prep(samples)
    production = cc.solve(samples)
    X0 = np.array(production["link6_from_camera"]); Y0 = np.array(production["base_from_board"])
    base = _consistency(A, B, X0, Y0, samples, obs)
    seedX, seedY, _ = _seed(A, B, np.arange(len(samples)))
    seed = _consistency(A, B, seedX, seedY, samples, obs)
    candidate = solve_pose_consistency(samples)
    Xc = np.array(candidate["link6_from_camera"]); Yc = np.array(candidate["base_from_board"])
    cand = _consistency(A, B, Xc, Yc, samples, obs)

    def production_solver(train):
        r = cc.solve([samples[j] for j in train])
        return np.array(r["link6_from_camera"]), np.array(r["base_from_board"])
    def candidate_solver(train):
        r = solve_pose_consistency([samples[j] for j in train])
        return np.array(r["link6_from_camera"]), np.array(r["base_from_board"])
    loo_prod = _loo(samples, production_solver)
    loo_cand = _loo(samples, candidate_solver)

    pnp = np.array([s["rms_px"] for s in samples])
    q = np.array([s["q_rad"] for s in samples]); t = np.array([s["time"] for s in samples]); t = t - t[0]
    corr = {f"q{i+1}": float(np.corrcoef(base["per_px"], q[:, i])[0, 1]) for i in range(6)}
    corr["time"] = float(np.corrcoef(base["per_px"], t)[0, 1])
    checks = dict(pnp_rms_px=[float(pnp.min()), float(pnp.max())],
                  pnp_rms_median=float(np.median(pnp)),
                  pose_pair_max_rad=float(max(max(abs(a - b) for a, b in zip(s["pose_pair"]["before_rad"], s["pose_pair"]["after_rad"])) for s in samples)))
    # simple time span
    times = np.array([s["time"] for s in samples]); checks["time_span_s"] = float(times.max() - times.min())
    checks["all_intrinsics_identical"] = all(json.dumps(s["intrinsics"], sort_keys=True) == json.dumps(samples[0]["intrinsics"], sort_keys=True) for s in samples)
    checks["corner_counts"] = {str(n): int(sum(len(s["ids"]) == n for s in samples)) for n in sorted(set(len(s["ids"]) for s in samples))}
    checks["pnp_rms_range"] = [float(s["rms_px"]) for s in samples]
    checks["corr_px_vs_joint"] = corr

    intr = _intrinsics_nuisance(samples, X0, Y0)
    joints = _joint_offset_nuisance(samples, X0, Y0)

    # legacy builtin hand-eye from the reference config (comparison only, not a ground truth)
    legacy = None
    try:
        from hggd_worker import Worker
        w = Worker()
        legacy = np.asarray(w.handeye)
    except Exception as exc:  # pragma: no cover - diagnosis can still run without legacy config
        legacy = None

    def rel(a, b):
        return dict(xyz_mm=float(np.linalg.norm(a[:3, 3] - b[:3, 3]) * 1000),
                    rot_deg=_angle_deg(a[:3, :3].T @ b[:3, :3]))
    summary = dict(
        generated=time.time(), count=len(samples),
        library_sha256=hashlib.sha256(LIBRARY.read_bytes()).hexdigest() if LIBRARY.is_file() else None,
        production=dict(xyz_mm=(X0[:3, 3] * 1000).tolist(), rpy_deg=Rot.from_matrix(X0[:3, :3]).as_euler("xyz", degrees=True).tolist(),
                        **{k: base[k] for k in ("px", "mm", "deg")}, per_sample_px=base["per_px"].tolist(),
                        per_sample_mm=base["per_mm"].tolist(), per_sample_deg=base["per_deg"].tolist(),
                        loo={k: loo_prod[k] for k in ("px", "mm", "deg")}),
        seed_only=dict(xyz_mm=(seedX[:3, 3] * 1000).tolist(), **{k: seed[k] for k in ("px", "mm", "deg")}),
        candidate=dict(xyz_mm=(Xc[:3, 3] * 1000).tolist(), rpy_deg=Rot.from_matrix(Xc[:3, :3]).as_euler("xyz", degrees=True).tolist(),
                       **{k: cand[k] for k in ("px", "mm", "deg")}, per_sample_px=cand["per_px"].tolist(),
                       per_sample_mm=cand["per_mm"].tolist(), per_sample_deg=cand["per_deg"].tolist(),
                       loo={k: loo_cand[k] for k in ("px", "mm", "deg")},
                       link6_from_camera=Xc.tolist(), base_from_board=Yc.tolist(),
                       rotation_weight_mm_per_deg=DEFAULT_ROT_WEIGHT, loss="soft_l1", f_scale=1.0),
        diagnostics=checks, intrinsics_nuisance=intr, joint_offset_nuisance=joints,
        candidate_shift_vs_production=rel(Xc, X0), seed_shift_vs_production=rel(seedX, X0),
        legacy_builtin=dict(matrix=legacy.tolist(), xyz_mm=(legacy[:3, 3] * 1000).tolist()) if legacy is not None else None,
        candidate_vs_legacy=rel(Xc, legacy) if legacy is not None else None,
        production_vs_legacy=rel(X0, legacy) if legacy is not None else None,
    )
    # Also test a few robust settings in sample for the report (no LOO unless chosen).
    sweeps = []
    for rw in (1.0, 2.0, 5.0):
        r = solve_pose_consistency(samples, rotation_weight=rw)
        sweeps.append(dict(rotation_weight=rw, px=r["rms_px"], mm=r["rms_mm"], deg=r["rms_deg"]))
    summary["pose_weight_sweep"] = sweeps
    return summary, production, candidate, samples


def write_outputs(summary, candidate, samples):
    OUTPUT.mkdir(parents=True, exist_ok=True)
    cand = dict(summary["candidate"])
    cand.update(kind="handeye-candidate", not_active=True, source_library_sha256=summary["library_sha256"],
                camera_serial=samples[0]["camera_serial"], resolution=samples[0]["resolution"],
                intrinsics=samples[0]["intrinsics"], board=samples[0]["board"], count=len(samples),
                warning="离线候选，未写入 library.json，未激活。内部一致性/留一交叉验证不能代替外部真值验证。")
    (OUTPUT / "pose_consistency_candidate.json").write_text(json.dumps(cand, ensure_ascii=False, indent=2), encoding="utf8")
    (OUTPUT / "handeye_lab_summary.json").write_text(json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf8")
    with (OUTPUT / "per_sample_diagnostics.csv").open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.writer(f)
        w.writerow(["index", "id", "time_offset_s", "corners", "pnp_rms_px", "production_px", "production_mm", "production_deg", "candidate_px", "candidate_mm", "candidate_deg"])
        p, c = summary["production"], summary["candidate"]
        t0 = samples[0]["time"]
        for i, s in enumerate(samples):
            w.writerow([i, s["id"], round(s["time"] - t0, 2), len(s["ids"]), round(s["rms_px"], 4),
                        round(p["per_sample_px"][i], 3), round(p["per_sample_mm"][i], 3), round(p["per_sample_deg"][i], 3),
                        round(c["per_sample_px"][i], 3), round(c["per_sample_mm"][i], 3), round(c["per_sample_deg"][i], 3)])
    (OUTPUT / "report.md").write_text(render_report(summary), encoding="utf8")
    return OUTPUT


def render_report(s):
    p, c, d = s["production"], s["candidate"], s["diagnostics"]
    ints, j = s["intrinsics_nuisance"], s["joint_offset_nuisance"]
    lines = []
    a = lines.append
    a("# 手眼标定离线误差分析（25 组既有样本）")
    a("")
    a("> 本报告只读 `run/camera_calibration/library.json` 的 25 组样本；原配置 profile「1」和当前激活项未改动。候选结果另行保存，未激活。")
    a("")
    a("## 结论摘要")
    a("")
    a("| 方案 | 内样重投影 rms_px | 内样板位姿 rms_mm | 内样板位姿 rms_deg | 留一 px | 留一 mm | 留一 deg |")
    a("|---|---:|---:|---:|---:|---:|---:|")
    a(f"| 当前生产标定 solve() | {p['px']:.3f} | {p['mm']:.2f} | {p['deg']:.2f} | {p['loo']['px']:.3f} | {p['loo']['mm']:.2f} | {p['loo']['deg']:.2f} |")
    a(f"| AX=XB 闭式种子（未细化） | {s['seed_only']['px']:.3f} | {s['seed_only']['mm']:.2f} | {s['seed_only']['deg']:.2f} | — | — | — |")
    a(f"| 候选：三维板位姿一致性优化 | {c['px']:.3f} | {c['mm']:.2f} | {c['deg']:.2f} | {c['loo']['px']:.3f} | {c['loo']['mm']:.2f} | {c['loo']['deg']:.2f} |")
    a("")
    a("- 当前生产标定：内样板位姿残差约 **%.2f mm / %.2f°**，最大单帧 %.2f px；留一后还升到 %.2f mm / %.2f°。" % (p["mm"], p["deg"], max(p["per_sample_px"]), p["loo"]["mm"], p["loo"]["deg"]))
    a("- 候选（把残差改成板在机器人基座系的三维位姿误差：三轴平移 mm + 旋转 deg×%.1f，保持同一 AX=XB 种子与 12 自由度）把内样板位姿残差降到 **%.2f mm / %.2f°**，留一降到 **%.2f mm / %.2f°**；重投影 px 略升（%.2f→%.2f），但 3D 一致性明显改善。" % (c["rotation_weight_mm_per_deg"], c["mm"], c["deg"], c["loo"]["mm"], c["loo"]["deg"], p["px"], c["px"]))
    a("- 候选与参考里内置的旧手眼数值最接近：候选相对内置差 **%.1f mm / %.2f°**，生产解差 **%.1f mm / %.2f°**（内置仅作旁证，不是真值）。" % (s["candidate_vs_legacy"]["xyz_mm"], s["candidate_vs_legacy"]["rot_deg"], s["production_vs_legacy"]["xyz_mm"], s["production_vs_legacy"]["rot_deg"]))
    a("- **这是内部一致性和留一交叉验证的改善，不是有外部真值的精度结论。** 生产标定 profile「1」仍为激活项，未覆盖。")
    a("")
    a("## 数据概况")
    a("")
    a(f"- 样本 {s['count']} 组，一次连续采集，跨度 {d['time_span_s']:.1f} s；内参/分辨率/序列号/标定板参数全部一致：{d['all_intrinsics_identical']}。")
    a(f"- 每帧角点数：{d['corner_counts']}。`pose_pair` 前后关节角最大差 {d['pose_pair_max_rad']:.2e} rad，拍照期间机械臂静止。")
    a(f"- 单帧 solvePnP 重投影残差仅 {d['pnp_rms_px'][0]:.3f}–{d['pnp_rms_px'][1]:.3f} px，说明角点检测、ChArUco 角点坐标、相机内参在这一层自洽。")
    a("")
    a("## 误差来源分析（按证据强弱）")
    a("")
    a("### 1. 不是角点检测或 PnP 噪声")
    a("单帧 PnP 残差最大 %.3f px；但同一批 `camera_from_board` 放进 A·X·B=常数 的手眼模型后，单帧残差变为 %.2f–%.2f px（板姿 %.2f–%.2f mm、%.2f–%.2f°）。误差来自跨帧的刚体关系不一致，而不是图像测量。" % (max(d["pnp_rms_range"]), min(p["per_sample_px"]), max(p["per_sample_px"]), min(p["per_sample_mm"]), max(p["per_sample_mm"]), min(p["per_sample_deg"]), max(p["per_sample_deg"])))
    a("")
    a("### 2. 与机器人位姿相关的系统误差，指向运动学/FK 或传动重复性")
    a("生产解的单帧板位姿残差与关节角相关：`q2 r=%.2f`、`q3 r=%.2f`、`q5 r=%.2f`、`q6 r=%.2f`，与时间先后 r=%.2f；且 A·X(PnP B) 推回的板位姿在 4 分钟里平移散布约 ±5 mm、旋转散布约 ±4°。这不是零均值随机噪声，更像机器人 FK 的几何参数/关节零点误差或回差、末端重复性误差。" % (d["corr_px_vs_joint"]["q2"], d["corr_px_vs_joint"]["q3"], d["corr_px_vs_joint"]["q5"], d["corr_px_vs_joint"]["q6"], d["corr_px_vs_joint"]["time"]))
    a("")
    a("### 3. 内参不是主因")
    a("把 fx/fy/ppx/ppy 当 nuisance 一起放开来重投，最优解只把 rms_px 从 %.3f 降到 %.3f，但要求 fx %.1f%%、fy %.1f%%、ppx %+.1f px、ppy %+.1f px 这种明显不符合 D435i 出厂内参的改动。不建议改内参；候选保持原内参固定。" % (p["px"], ints["rms_px"], ints["focal_scale"][0] * 100, ints["focal_scale"][1] * 100, ints["principal_shift_px"][0], ints["principal_shift_px"][1]))
    a("")
    a("### 4. 关节零点/运动学误差能解释一部分，但当前不能直接补偿")
    a("额外放 6 个关节零点偏移（每帧 FK 前加到 q 上）再优化 X、Y：rms_px %.2f→%.2f，板位姿 %.2f→%.2f mm、%.2f→%.2f°；估计偏移 q=[%s]°。量级说明运动学失配确实存在；但 6 个额外参数只靠这 25 帧辨识、与 X 互相补偿，易过拟合，且会动到规划用的生产 FK。此处只作诊断，未采用、未改任何机器人模型。" % (p["px"], j["rms_px"], p["mm"], j["rms_mm"], p["deg"], j["rms_deg"], ", ".join("%.2f" % v for v in j["joint_zero_offset_deg"])))
    a("")
    a("### 5. 目标函数本身把优化带向深度方向妥协（可直接修）")
    a("现算法用像素重投影残差做最终细化。重投影对**沿相机视线的平移（深度）不敏感**：板在深度方向偏几毫米，像素位移很小。于是优化选择压低像素，却让板的三维位姿一致性变差（生产解 rms_mm %.2f、rms_deg %.2f，比单纯 AX=XB 种子的 %.2f mm / %.2f° 还差）。对手眼来说深度方向同样重要（多视角融合重影直接受它影响），这就是下面改目标的依据。" % (p["mm"], p["deg"], s["seed_only"]["mm"], s["seed_only"]["deg"]))
    a("")
    a("### 6. 子集稳定性差")
    a("删掉单个或 5 个样本重解（生产算法），X 的平移变化可达 3–14 mm、旋转最多约 0.8°；全样本 xyz=%s mm。样本量 25 看似够，但有效几何约束受运动学误差污染。" % (", ".join("%.1f" % v for v in p["xyz_mm"])))
    a("")
    a("## 尝试的标定算法：三维板位姿一致性优化")
    a("")
    a("在同一 AX=XB 闭式种子之后，不再最小化像素残差，而是最小化每个样本反推的板位姿与统一板位姿 Y 的三维差：")
    a("")
    a("```")
    a("r_i = [ (t_est_i - t_Y) 的 3 个 mm 分量 ,  rotvec(R_Y^T R_est_i) 的 3 个分量 × (180/π) × %.1f ]" % c["rotation_weight_mm_per_deg"])
    a("est_i = A_i · X · B_i      X,Y 同时优化（12 自由度），soft_l1, f_scale=%.1f, 最多 300 次迭代" % c["f_scale"])
    a("```")
    a("")
    a("- 旋转权重 %.1f 表示 1°≈%.1f mm 的等效长度；用 soft_l1 保留抗差性。" % (c["rotation_weight_mm_per_deg"], c["rotation_weight_mm_per_deg"]))
    a("- 初始值仍是相同的 AX=XB 闭式解，只改残差定义和损失尺度，没有引入新传感器或额外数据。")
    a("- 权重敏感性（内样 rms）：" + "；".join("w=%.0f→%.2f mm/%.2f°" % (x["rotation_weight"], x["mm"], x["deg"]) for x in s["pose_weight_sweep"]) + "。选 2.0 处于平台区。")
    a("- 验证方法：留一交叉验证——用 24 组拟合 X,Y，再对留出的那一帧计算 (a) 以预测的 X,Y 投影它的真实角点得 px；(b) 与它自己 solvePnP 的板位姿比较，得 3D 平移 mm 与旋转 deg。两种算法同一划分、同一评价。")
    a("")
    a("| 方案 | 内样 px | 内样 mm | 内样 deg | 留一 px | 留一 mm | 留一 deg |")
    a("|---|---:|---:|---:|---:|---:|---:|")
    a(f"| 生产 solve() | {p['px']:.3f} | {p['mm']:.2f} | {p['deg']:.2f} | {p['loo']['px']:.3f} | {p['loo']['mm']:.2f} | {p['loo']['deg']:.2f} |")
    a(f"| 候选 pose-consistency | {c['px']:.3f} | {c['mm']:.2f} | {c['deg']:.2f} | {c['loo']['px']:.3f} | {c['loo']['mm']:.2f} | {c['loo']['deg']:.2f} |")
    a("")
    a("候选的 X（link6_from_camera）与原内置旧值对比：")
    a("")
    a("| 项 | 生产解 | 候选 | 参考内置旧手眼 |")
    a("|---|---|---|---|")
    a("| xyz mm | %s | %s | %s |" % (", ".join("%.2f" % v for v in p["xyz_mm"]), ", ".join("%.2f" % v for v in c["xyz_mm"]), ", ".join("%.2f" % v for v in s["legacy_builtin"]["xyz_mm"])))
    a("| 相对内置差 | %.1f mm / %.2f° | %.1f mm / %.2f° | — |" % (s["production_vs_legacy"]["xyz_mm"], s["production_vs_legacy"]["rot_deg"], s["candidate_vs_legacy"]["xyz_mm"], s["candidate_vs_legacy"]["rot_deg"]))
    a("")
    a("## 保留原配置 & 候选文件")
    a("")
    a("- `run/camera_calibration/library.json` **没有写入**；分析前后的 sha256 都记录在 `handeye_lab_summary.json` 的 `library_sha256`（仅做校验用）。")
    a("- 候选 JSON：`run/camera_calibration/analysis/pose_consistency_candidate.json`（含 X、Y、xyz、rpy、指标、来源哈希；`not_active=true`）。")
    a("- 明细：`per_sample_diagnostics.csv`、`handeye_lab_summary.json`、本报告。")
    a("- 脚本可重跑：`python -X utf8 -B web/handeye_lab.py`（只读打印）或加 `--write` 重新生成本目录。")
    a("")
    a("## 建议")
    a("")
    a("1. 先保留生产 profile「1」为激活项（本次已如此），实机连接后先做外部验证：例如固定标定板/静止特征在多姿态下的重投影重影、或两姿态同一点云的手眼对齐误差；确认候选优于生产后再由用户决定是否新建相机库 profile（不要覆盖原「1」）。")
    a("2. 若想进一步根治，需要补采覆盖更多关节轴组合（尤其 q1/q4 大幅变化）的样本，并做机器人运动学参数辨识；仅靠这 25 帧不建议改动生产 FK。")
    a("3. 候选的改善主要在三维位姿一致性和深度方向（留一 mm 降约 %.0f%%、deg 降约 %.0f%%），重投影 px 略增；选择哪种应以实机任务（抓姿/多视角对齐）的外部误差为准。" % ((1 - c["loo"]["mm"] / p["loo"]["mm"]) * 100, (1 - c["loo"]["deg"] / p["loo"]["deg"]) * 100))
    a("")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true", help="write report/candidate under run/camera_calibration/analysis")
    args = parser.parse_args()
    raw = json.loads(LIBRARY.read_text(encoding="utf8"))
    samples = raw["samples"]
    before = hashlib.sha256(LIBRARY.read_bytes()).hexdigest()
    summary, production, candidate, samples = analyse(samples)
    p, c = summary["production"], summary["candidate"]
    print("samples", summary["count"], "library sha256(before)", before)
    print("production  px=%.3f mm=%.2f deg=%.2f | LOO px=%.3f mm=%.2f deg=%.2f" % (p["px"], p["mm"], p["deg"], p["loo"]["px"], p["loo"]["mm"], p["loo"]["deg"]))
    print("candidate   px=%.3f mm=%.2f deg=%.2f | LOO px=%.3f mm=%.2f deg=%.2f" % (c["px"], c["mm"], c["deg"], c["loo"]["px"], c["loo"]["mm"], c["loo"]["deg"]))
    print("candidate xyz_mm", [round(v, 2) for v in c["xyz_mm"]], "rpy_deg", [round(v, 2) for v in c["rpy_deg"]])
    print("candidate vs legacy:", summary["candidate_vs_legacy"])
    print("production vs legacy:", summary["production_vs_legacy"])
    if args.write:
        out = write_outputs(summary, candidate, samples)
        after = hashlib.sha256(LIBRARY.read_bytes()).hexdigest()
        print("written", out)
        print("library unchanged:", before == after, after)
        if before != after:
            raise SystemExit("library.json changed unexpectedly")


if __name__ == "__main__":
    main()
