'use strict';
// Fixed-tip calibration: R_base_flange * tcp_flange + p_base_flange = pivot_base.
// Millimetres throughout; only flange(q) accepts joint angles, in degrees.
// This module neither changes the displayed model nor applies controller settings.
window.TcpCalibrationMath = (() => {
  const MAX_CONDITION = 1000;
  const fail = (code, message, diagnostics = {}) => {
    const error = new Error(message);
    error.code = code;
    error.diagnostics = diagnostics;
    throw error;
  };
  const vector = (value, size) => Array.isArray(value) && value.length === size && value.every(Number.isFinite);
  const dot = (a, b) => a.reduce((sum, x, i) => sum + x * b[i], 0);
  const norm = a => Math.hypot(...a);
  const rotate = (r, p) => [0, 1, 2].map(i => dot(r.slice(3 * i, 3 * i + 3), p));
  function validRotation(r) {
    if (!vector(r, 9)) return false;
    for (let i = 0; i < 3; ++i) for (let j = 0; j < 3; ++j) {
      if (Math.abs(dot(r.slice(3*i, 3*i+3), r.slice(3*j, 3*j+3)) - (i === j ? 1 : 0)) > 1e-6) return false;
    }
    const det = r[0]*(r[4]*r[8]-r[5]*r[7])-r[1]*(r[3]*r[8]-r[5]*r[6])+r[2]*(r[3]*r[7]-r[4]*r[6]);
    return Math.abs(det - 1) <= 1e-6;
  }

  function flange(q) {
    if (!vector(q, 6)) fail('INVALID_JOINTS', '需要六个有限的实测关节角，单位为度。');
    if (typeof robotData === 'undefined' || typeof THREE === 'undefined') fail('MODEL_UNAVAILABLE', '机械臂模型尚未加载。');
    const world = new THREE.Matrix4();
    const names = ['base_link', 'link1', 'link2', 'link3', 'link4', 'link5', 'link6'];
    for (let i = 0; i < names.length; ++i) {
      const link = robotData[names[i]];
      if (!link || link.parent !== (i ? names[i-1] : 'world') || !vector(link.p, 3) || !vector(link.r, 3)) {
        fail('MODEL_FRAME', '模型法兰链定义不完整。');
      }
      const local = new THREE.Matrix4().makeRotationFromEuler(new THREE.Euler(...link.r, 'ZYX'));
      local.setPosition(...link.p);
      world.multiply(local);
      if (i) world.multiply(new THREE.Matrix4().makeRotationZ(q[i-1] * Math.PI / 180));
    }
    const e = world.elements;
    return {p: [e[12], e[13], e[14]], r: [e[0], e[4], e[8], e[1], e[5], e[9], e[2], e[6], e[10]], q: q.slice()};
  }

  // One-sided Jacobi SVD for at most 24 rows and six columns. Working directly
  // on A avoids squaring its condition number through normal equations.
  function decompose(rows) {
    const columns = Array.from({length: 6}, (_, j) => rows.map(row => row[j]));
    const v = Array.from({length: 6}, (_, j) => Array.from({length: 6}, (_, i) => i === j ? 1 : 0));
    for (let sweep = 0; sweep < 80; ++sweep) {
      let changed = false;
      for (let p = 0; p < 5; ++p) for (let q = p + 1; q < 6; ++q) {
        const a = dot(columns[p], columns[p]), b = dot(columns[q], columns[q]), cross = dot(columns[p], columns[q]);
        if (!a || !b || Math.abs(cross) <= 1e-14 * Math.sqrt(a*b)) continue;
        const tau = (b-a) / (2*cross);
        const t = (tau < 0 ? -1 : 1) / (Math.abs(tau) + Math.hypot(1, tau));
        const c = 1 / Math.hypot(1, t), s = c*t;
        for (const data of [columns, v]) {
          const left = data[p], right = data[q];
          for (let i = 0; i < left.length; ++i) {
            const x = left[i], y = right[i];
            left[i] = c*x-s*y;
            right[i] = s*x+c*y;
          }
        }
        changed = true;
      }
      if (!changed) return columns.map((column, i) => ({column, v: v[i], sigma: norm(column)})).sort((a, b) => b.sigma-a.sigma);
    }
    fail('NUMERICAL_FAILURE', '标定方程未能稳定求解，请重新采集姿态。');
  }

  function solve(samples) {
    if (!Array.isArray(samples) || ![4, 8].includes(samples.length)) fail('SAMPLE_COUNT', '需要完整记录 4 个或 8 个不同姿态。');
    samples.forEach((sample, i) => {
      if (!sample || !vector(sample.p, 3) || !validRotation(sample.r) || (sample.q !== undefined && !vector(sample.q, 6))) {
        fail('INVALID_SAMPLE', `第 ${i+1} 个姿态数据无效；位置须为毫米，旋转须为行优先的正交矩阵。`, {sample_index: i});
      }
      for (let j = 0; j < i; ++j) {
        if (norm(sample.r.map((x, k) => x-samples[j].r[k])) < 1e-6) {
          fail('DUPLICATE_POSE', `第 ${j+1}、${i+1} 个姿态重复，请改变工具朝向后重新记录。`, {sample_indices: [j, i]});
        }
      }
    });
    const count = samples.length;
    const center = [0, 1, 2].map(j => samples.reduce((sum, sample) => sum + sample.p[j]/count, 0));
    const rows = [], b = [];
    for (const sample of samples) for (let j = 0; j < 3; ++j) {
      rows.push([...sample.r.slice(3*j, 3*j+3), ...[0, 1, 2].map(k => k === j ? -1 : 0)]);
      b.push(-(sample.p[j]-center[j]));
    }
    const svd = decompose(rows), singular = svd.map(item => item.sigma);
    const rank = singular.filter(value => value > singular[0]*1e-10).length;
    const condition = rank === 6 ? singular[0]/singular[5] : Infinity;
    const diagnostics = {rank, condition, singular_values: singular, max_condition: MAX_CONDITION, sample_count: count};
    if (rank !== 6) fail('RANK_DEFICIENT', '姿态不足以确定 TCP：请绕不同方向转动工具，避免只绕同一轴。', diagnostics);
    if (!Number.isFinite(condition) || condition > MAX_CONDITION) fail('INSUFFICIENT_ORIENTATION', '工具朝向变化太小，标定结果不稳定；请扩大不同方向的姿态变化。', diagnostics);
    const x = Array(6).fill(0);
    for (const item of svd) {
      const coefficient = dot(item.column, b)/(item.sigma*item.sigma);
      for (let j = 0; j < 6; ++j) x[j] += item.v[j]*coefficient;
    }
    const tcp = x.slice(0, 3), pivot = x.slice(3).map((value, i) => value+center[i]);
    const residualVectors = samples.map(sample => rotate(sample.r, tcp).map((value, i) => value+sample.p[i]-pivot[i]));
    const residuals = residualVectors.map(norm);
    const rms = norm(residuals)/Math.sqrt(count), maximum = Math.max(...residuals);
    if (![...tcp, ...pivot, rms, maximum].every(Number.isFinite)) fail('NUMERICAL_FAILURE', '标定计算超出有效数值范围。', diagnostics);
    return {tcp_mm: tcp, tcp: tcp.slice(), pivot_mm: pivot, residuals_mm: residuals,
      residual_vectors_mm: residualVectors, rms_mm: rms, max_mm: maximum, ...diagnostics,
      frame: 'link6', length_unit: 'mm', orientation_calibrated: false};
  }
  return Object.freeze({flange, solve});
})();
