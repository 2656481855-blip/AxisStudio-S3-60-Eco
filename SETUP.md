# AxisStudio 部署与验证

**仅更换 Windows 上位机且沿用已有工控机**时，按 [换机交接指南](HANDOFF.md) 恢复现场参数。第 2 节的通用编译只适用于独立构建目录，不要覆盖已恢复的 `SpeedJog/bin`。

工作台在 Windows，D435i 接在 Windows 端。视觉推理和规划用同机的 Ubuntu-24.04 WSL。控制器只部署到匹配的 Linux x86-64 工控机。若只需检查代码，运行 [README](README.md) 的离线测试即可。

## 1. Windows 工作站

请把仓库放在 Windows 本地盘，从 [v1.0.0-curobo](https://github.com/2656481855-blip/AxisStudio-S3-60-Eco/releases/tag/v1.0.0-curobo) 下载下面三项到仓库的 `.model-tools/checkpoints`。可按 [交接指南](HANDOFF.md) 匿名下载。Git 克隆和源码 ZIP 不含这些附件。

| 原始文件名 | 模型 | 字节 |
| --- | --- | ---: |
| `sam2.1_hiera_small.pt` | SAM 2.1 Small | 184416285 |
| `checkpoint-rs.tar` | GraspNet RealSense | 12468415 |
| `realsense_checkpoint` | HGGD RealSense | 41460595 |

已装并登录 GitHub CLI 时，可用以下 PowerShell 命令代替手工下载。所有脚本都从仓库根目录运行。

```powershell
gh release download v1.0.0-curobo --pattern "sam2.1_hiera_small.pt" --pattern "checkpoint-rs.tar" --pattern "realsense_checkpoint" --dir .model-tools/checkpoints
```

工作站需有 Python 3.11、OpenSSH 和 WSL。创建独立的相机环境。SAM 源码已随仓库提供。若已有环境，可将 `AXIS_SAM_PYTHON` 设置成其解释器的完整路径。

```powershell
py -3.11 -m venv .venv-sam2-gpu
$python = ".\.venv-sam2-gpu\Scripts\python.exe"
& $python -m pip install torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128
& $python -m pip install numpy opencv-python pillow pyyaml hydra-core iopath tqdm pyrealsense2==2.56.5.9235
& $python -c "import torch, pyrealsense2, cv2; print(torch.cuda.is_available())"
```

启动脚本另从 PATH 调用 `python.exe` 运行网页。可在已激活的 Python 环境运行。`-CheckOnly` 仅检查入口。

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\SpeedJog\web\Start-SpeedJog.ps1 -CheckOnly
```

### 视觉标定与相机库

运行网页的 Windows Python 也需安装标定依赖，使用同一解释器运行 `python -m pip install numpy scipy "opencv-python>=4.8"`。打开 `/camera` 连接末端相机，固定 5×7 的 ChArUco 板，字典 DICT_5X5_1000，方格和标记默认 20 / 15 mm，按实测尺寸填写。

在实机示教中调整角度，停稳后回到视觉标定，点击“拍照并记录位姿”。建议绕不同轴采集 10–15 组。点击记录可回看识别角点。“一键计算标定”使用设备彩色流内参和实测法兰位姿，计算相机光学系到 link6 的变换。检查重投影及标定板位置、角度误差，移除异常记录后可重新计算。命名保存后，手动点击“应用相机”才能切换点云、GraspNet 和 HGGD。切换会使旧抓姿和路径失效。相机库和原始记录保存在 `SpeedJog/run/camera_calibration/`，不纳入 Git。“移除”和“新建一组”仅更新采集列表，原始照片仍保存在本机。

## 2. WSL 本地构建

原环境为 Ubuntu 24.04、Python 3.12、ROS 2 Jazzy、MoveIt 2、NVIDIA CUDA Toolkit 12.8、PyTorch 2.8。先配好 ROS 软件源、驱动和 CUDA。用 `nvidia-smi` 和 `nvcc --version` 核对 GPU 与编译器。在仓库根目录打开 Ubuntu-24.04 的 Bash。

```bash
sudo apt install build-essential cmake git python3-venv python3-numpy python3-scipy python3-yaml python3-opencv python3-colcon-common-extensions ros-jazzy-moveit ros-jazzy-robot-state-publisher
python3 tools/prepare_wsl.py
(
  source /opt/ros/jazzy/setup.bash
  cd ~/ESTUN_ros_ws
  colcon build --packages-select s360eco_description s360eco_moveit --cmake-args -DBUILD_TESTING=OFF
)
# 仅全新通用构建。迁移原机已补偿的三个程序时跳过此行。
bash tools/build_local.sh
```

`prepare_wsl.py` 校验 [三份权重](weights.json)，复制模型、夹爪标定和推理源文件，核对 15 个模型输入，再为当前路径生成 cuRobo 配置。若目标目录已有工程，它会退出以免覆盖。原工作区已配置、只移动了仓库时可运行 `python3 cuRobo/prepare.py`。若校验失败，请核对对应文件；已重新标定的工位需要重新生成与实际一致的模型并核对碰撞场景。

`tools/build_local.sh` 编译随项目提供的 libccd、FCL、控制器和验证工具。网页所需的 `program_planner`、`check_segment`、`check_program_upload` 位于 `SpeedJog/bin`。编译过程不会启动控制器。

## 3. 各自独立的 GPU 环境

以下在新 WSL 环境使用。原机器使用 RTX 5070 Ti Laptop GPU，算力 12.0。其他 GPU 按实际情况设置 `TORCH_CUDA_ARCH_LIST`。下述路径假定 CUDA 12.8 装在 `/usr/local/cuda-12.8`。编译第三方扩展可能需要匹配驱动、编译器和 CUDA 头文件。

```bash
export CUDA_HOME=/usr/local/cuda-12.8
export PATH="$CUDA_HOME/bin:$PATH"
export TORCH_CUDA_ARCH_LIST=12.0
export MAX_JOBS=3
ws="$HOME/ESTUN_ros_ws"
for v in "$ws/deploy/gpu" "$HOME/venvs/hggd" "$HOME/venvs/curobo"; do
  python3 -m venv "$v"
  "$v/bin/python" -m pip install -U pip wheel 'setuptools<81' ninja
  "$v/bin/python" -m pip install torch==2.8.0 torchvision==0.23.0 --index-url https://download.pytorch.org/whl/cu128
done
for v in "$ws/deploy/gpu" "$HOME/venvs/hggd"; do
  "$v/bin/python" -m pip install numpy==1.26.4 scipy==1.15.3 opencv-python==4.11.0.86 open3d-cpu==0.19.0 pyyaml pillow transforms3d matplotlib tqdm cython
done
```

### GraspNet

```bash
gpu="$HOME/ESTUN_ros_ws/deploy/gpu/bin/python"
src="$HOME/ESTUN_ros_ws/Graspnet/source"
# 仅加载项目对应的 API 版本
"$gpu" -c 'import pathlib,sysconfig,sys; (pathlib.Path(sysconfig.get_path("purelib"))/"axis-graspnet.pth").write_text(sys.argv[1]+"\n")' "$src"
"$gpu" -m pip install --no-build-isolation --no-deps ./third_party/grasp_nms
for ext in knn pointnet2; do
  (cd "$src/graspnet-baseline/$ext" && "$gpu" -m pip install --no-build-isolation --no-deps .)
done
"$gpu" -c 'import graspnetAPI, grasp_nms, pointnet2._ext, knn_pytorch.knn_pytorch'
```

### HGGD

```bash
~/venvs/hggd/bin/python -m pip install numba iopath fvcore scikit-image
git clone https://github.com/facebookresearch/pytorch3d.git ~/third_party/pytorch3d-hggd
git -C ~/third_party/pytorch3d-hggd checkout 47f40e388a0273756371c9b70838f54061d59177
python3 hggd-build-pytorch3d.py
~/venvs/hggd/bin/python -c 'from pytorch3d.ops import knn_points'
```

`third_party/HGGD` 已合入本机兼容修改，无需再次应用补丁。[HGGD 环境记录](HGGD_ENVIRONMENT.md) 供对照。

### cuRobo

```bash
gpuplan="$HOME/venvs/curobo/bin/python"
"$gpuplan" -m pip install -r cuRobo/linux-cp312.lock
git clone --depth 1 --branch v0.9.0 https://github.com/NVlabs/curobo.git ~/ESTUN_ros_ws/deploy/curobo-0.9.0
SETUPTOOLS_SCM_PRETEND_VERSION=0.9.0 "$gpuplan" -m pip install --no-build-isolation --no-deps -e ~/ESTUN_ros_ws/deploy/curobo-0.9.0
"$gpuplan" -m pip check
"$gpuplan" -c 'from curobo.motion_planner import MotionPlannerCfg; import torch; print(torch.cuda.is_available())'
```

[GraspNet](graspnet-environment-lock.txt) 和 [HGGD](hggd-environment-lock.txt) 的版本清单用于对照原环境。涉及本地编译的模块需单独构建。

## 4. 工控机与启动

同一台设备已有匹配控制器时，无需重新部署。原工程要求本机有线地址 `192.168.10.20`，工控机 `seuauto@192.168.10.10`，目录 `/home/seuauto/1009/AxisSpeedJog_20261222`。连接设置见 [relay.py](SpeedJog/web/relay.py)。先由管理员核验 SSH 主机指纹、设置本机密钥认证，保持严格主机校验。仓库不含登录凭据。

需要重新打包时，在干净的 Git 检出中完成第 2 步，再从 WSL 运行 `python3 SpeedJog/tools/package_vendor_release.py`。输出位于 `SpeedJog/package/axis-<提交号>`，包含 AxisRelease/1 清单、源码归档、二进制和受管服务文件。打包不会上传或安装。`examples/controller-sha256.txt` 记录原机二进制的哈希，重编译的路径、工具链和静态库可使哈希改变。

[安装工具](SpeedJog/tools/install_release.py) 针对已配置 EtherCAT、受管服务权限和现场停机流程的同型号工控机。由现场管理员核对整包、控制器退出状态和驱动下使能后，按 `--release-dir` 和独立核对的 `--manifest-sha256` 安装。新工控机需要另行配置实时系统、驱动与总线，仓库不包含整机镜像。

Windows 双击 `SpeedJog/web/Launch-SpeedJog.vbs` 打开工作台，或从 PowerShell 运行 `.\SpeedJog\web\Start-SpeedJog.ps1 -NoObserve` 关闭启动时的自动观测。地址为 `http://127.0.0.1:8786/`。正式使用前，请确认连接的工控机、工具与场景均匹配，完成现场验证。旧网页进程仍在运行时，启动器会复用原服务。
