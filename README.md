# AxisStudio · ESTUN S3-60 Eco

这份工程保存了 2026-12-24 使用的本机工作台、视觉抓取、运动规划和 SpeedJog 工控机控制器。适用于末端安装 D435i 的 S3-60 Eco。复用时先读 [安装和验证](SETUP.md)，模型文件单独放在 [Releases](https://github.com/2656481855-blip/AxisStudio-S3-60-Eco/releases)。

| 目录 | 作用 |
| --- | --- |
| [SpeedJog/web](SpeedJog/web) | 浏览器工作台、实机示教、点位库、TCP 工具、MoveJ / MoveL / MoveC 编程、速度倍率和受管电源接口 |
| [SpeedJog/vision](SpeedJog/vision) | RGB-D 同步冻结、SAM 2.1 选物和合并、GraspNet / HGGD 切换、点云、热力图、接近与返回 |
| [cuRobo](cuRobo) | 独立 GPU 进程，规划预抓取和返回的关节路径。MoveIt 2 负责逆解、直线接近和场景检查 |
| [AxisJog](AxisJog)、[SpeedJog/controller](SpeedJog/controller) | 实时运动、EtherCAT、夹爪与电源、原始 STL 碰撞校验 |
| [AxisStudio](AxisStudio)、[Heatmap-grasp-reference](Heatmap-grasp-reference) | 3D 资源、参考抓取算法、机器人模型和标定配置 |

抓姿搜索保留原始抓姿，比较 180° 等效方向和不同倾角，按六轴加权代价选解。深度优化只沿夹爪自身 Z 轴平移。实机运动仍需通过控制器校验。

## 先做离线检查

在已登录并获项目访问权限的电脑上，用 PowerShell 执行。下面的测试只读本地样例，不启动网页、相机或控制器。

```powershell
git clone https://github.com/2656481855-blip/AxisStudio-S3-60-Eco.git
Set-Location AxisStudio-S3-60-Eco
# 使用 Python 3.11 和 Node.js，环境单独放在当前目录
py -3.11 -m venv .venv-check
.\.venv-check\Scripts\python.exe -m pip install numpy opencv-python pyyaml scipy
.\.venv-check\Scripts\python.exe -B -X utf8 tools\check_offline.py
```

## 复用边界

- 当前实机工具“夹爪2”的两指尖中点相对法兰为 `[-5.422, 5.307, 243.5] mm`，见 [示例](examples/active_tcp.json)。新安装不自动启用该工具。更换支架、夹爪、相机或工位后，必须重新核对手眼、TCP、夹爪开口、工作台、基座和周边障碍物。
- 工程包含本设备的静态配置和测试数值。浏览器点位、个人账号凭据、SSH 私钥、相机画面、运行日志、缓存和虚拟环境均未随仓库分发。请在目标机重新建立登录和标定。
- 本次发布只做离线验证。未向工控机安装、上电、执行抓取或试动。不要把网页停止按钮当作实体急停。

## 来源

抓取参考 [Heatmap-grasp d746a4e](https://github.com/ldy2310399435/Heatmap-grasp/tree/d746a4e7121e07c4361901240543d968248813e6)。第三方组件包括 [SAM 2](https://github.com/facebookresearch/sam2)、[HGGD](https://github.com/THU-VCLab/HGGD/tree/69580ffefc70247e982f08f3d80d619561919b5e)、[GraspNet](https://github.com/graspnet/graspnet-baseline)、[cuRobo](https://github.com/NVlabs/curobo/tree/v0.9.0)、FCL、libccd、Eigen 和设备 SDK。依赖、模型、权重保留各自授权条件。仓库按项目组私有共享整理，向外再分发前请核对许可。
