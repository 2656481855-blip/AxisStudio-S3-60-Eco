# HGGD isolated environment

Prepared for the Heatmap-grasp `d746a4e7121e07c4361901240543d968248813e6` adapter.
No camera, ROS graph, controller connection or robot motion is part of this setup.

- Interpreter (WSL Ubuntu-24.04): `~/venvs/hggd/bin/python`
- HGGD source: `~/third_party/HGGD`
- Official HGGD commit: `69580ffefc70247e982f08f3d80d619561919b5e`
- Checkpoint: `~/third_party/HGGD/realsense_checkpoint`
- Windows source/checkpoint mirror: `third_party/HGGD/`
- PyTorch3D build source: `~/third_party/pytorch3d-hggd`
- PyTorch3D official commit: `47f40e388a0273756371c9b70838f54061d59177`
- Build log: `~/third_party/pytorch3d-hggd-build.log`

The new venv has independent package files copied from the existing CUDA 12.8
environment, followed by HGGD-only dependency installation. The old GPU and SAM
environments were not modified. Python 3.12.3, PyTorch 2.8.0+cu128 and NumPy
1.26.4 replace the historical Python 3.8/Torch 1.11 recipe because this machine
has an RTX 5070 Ti Laptop GPU (sm_120). `hggd-environment-lock.txt` records the
installed packages. CUDA 12.8 headers/compiler are reused read-only.

## Official checkpoint provenance

The README's original Tsinghua Cloud link is unavailable. HGGD collaborator
ChenThree published this replacement in the official repository:

- https://github.com/THU-VCLab/HGGD/issues/20#issuecomment-2396010008
- https://drive.google.com/drive/folders/1IV9gmD4u67KjhciJob4Y0Bc7JBY4kF0K
- RealSense file ID: `1t0ZDmuxPI3VLas0aNdxcGhAI-LXAEvAH`
- Size: 41,460,595 bytes
- SHA256: `b95da06d8723298ad28e4c720c3a6a8af73dfe6f2e8126f43de8845bf62ad6df`

The downloaded file loads with `torch.load(..., weights_only=True)`, not arbitrary
pickle execution. Keys: `anchor` (297 entries), `local` (76), `optimizer`,
`gamma` (7) and `beta` (7).

## Compatibility changes

Only the isolated HGGD source is patched; the requested Heatmap-grasp reference
checkout remains unchanged. The original source is retained by its Git commit.
`hggd-local-compat.patch` contains the full diff:

1. `dataset/config.py`: calibrated `set_custom_intrinsic()` with shape, finite
   value and positive focal-length validation; returned matrices are copies.
2. `customgraspnetAPI/utils/utils.py`: the same calibrated intrinsics are used by
   grasp projection and point-cloud projection.
3. `dataset/collision_detector.py`: when Cupoch is unavailable, only voxel
   downsampling runs through Open3D CPU; existing GPU collision tests remain.

No model architecture, learned tensor, heatmap threshold or grasp strategy is
changed. Cupoch fallback can differ in voxel ordering/boundary partitioning and
has CPU transfer cost; this is not a claim of identical latency to Cupoch.

## Validation

Historical verification on the original PC only (the script and private RGB-D capture are excluded). The original offline check covered strict model state dictionaries, CUDA FPS/KNN/
ball-query operations, calibrated intrinsics, collision-downsample import and
the anchor heatmap on an existing frozen RGB-D capture. Results are written to
`hggd-offline-check.json` when the check is run. It does not open any device.

Completed successfully: PyTorch3D 0.7.9 compiled for sm_120; both model state
dictionaries loaded with strict matching; all three CUDA operators passed;
the frozen frame produced a finite `[1, 1, 640, 360]` heatmap. `pip check`
reported no broken requirements. This validates environment/loading/computation,
not final grasp candidates, motion planning or real-world grasp success.

`hggd-build-pytorch3d.py` rebuilds PyTorch3D into this venv using CUDA 12.8,
sm_120 and three compile jobs. Public downloads were performed through Windows
because WSL's existing proxy/DNS was unavailable; network settings were left
unchanged.
