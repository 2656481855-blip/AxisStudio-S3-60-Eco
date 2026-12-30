# AxisStudio · ESTUN S3-60 Eco

**更换上位机请先读 [换机交接指南](HANDOFF.md)**。同一台工控机继续使用时，需迁移旧机的关节补偿、规划程序、相机库与当前工具。仅克隆仓库无法恢复工位状态。

适用于末端安装 D435i 的 S3-60 Eco。仓库提供 Windows 工作台、视觉抓取、运动规划和 SpeedJog 工控机源码。详见 [安装和验证](SETUP.md) 和 [模型权重](https://github.com/2656481855-blip/AxisStudio-S3-60-Eco/releases/tag/v1.0.0-curobo)。

| 目录 | 作用 |
| --- | --- |
| [SpeedJog/web](SpeedJog/web) | 浏览器工作台、实机示教、点位库、TCP 工具、MoveJ / MoveL / MoveC 编程、速度倍率和受管电源接口 |
| [SpeedJog/vision](SpeedJog/vision) | RGB-D 同步冻结、SAM 2.1 选物和合并、GraspNet / HGGD 切换、点云、热力图、接近与返回 |
| [cuRobo](cuRobo) | 独立 GPU 进程，规划预抓取和返回的关节路径。MoveIt 2 负责逆解、直线接近和场景检查 |
| [AxisJog](AxisJog)、[SpeedJog/controller](SpeedJog/controller) | 实时运动、EtherCAT、夹爪与电源、原始 STL 碰撞校验 |
| [AxisStudio](AxisStudio)、[Heatmap-grasp-reference](Heatmap-grasp-reference) | 3D 资源、参考抓取算法、机器人模型和标定配置 |

抓姿搜索保留原始抓姿，比较 180° 等效方向和不同倾角，按六轴加权代价选解。深度优化只沿夹爪自身 Z 轴平移。实机运动仍需通过控制器校验。

## 先做离线检查

在 Windows PowerShell 执行。公开仓库可匿名克隆。下面的测试使用本地样例，不启动相机或控制器。

```powershell
git clone https://github.com/2656481855-blip/AxisStudio-S3-60-Eco.git
Set-Location AxisStudio-S3-60-Eco
# 使用 Python 3.11 和 Node.js，环境单独放在当前目录
py -3.11 -m venv .venv-check
.\.venv-check\Scripts\python.exe -m pip install numpy opencv-python pyyaml scipy
.\.venv-check\Scripts\python.exe -B -X utf8 tools\check_offline.py
```

## 复用边界

- [历史工具示例](examples/active_tcp.json) 仅演示文件格式。TCP 工具库支持为各工具保存最大净开口。应用后两种模型共用该参数，旧记录缺省 46 mm。当前 C50 安装使用反向开合映射，迁移后需核对实际方向与开口。
- 支持相机库、手眼与关节联合标定、单视角和多视角采集、自动配准、融合及选物。已有现场补偿时不要用通用构建覆盖本地规划程序。控制器中的数值范围不能作为真实机械限位，详见 [换机验收](HANDOFF.md)。
- 工程包含本设备的静态配置和测试数值。浏览器点位、个人账号凭据、SSH 私钥、相机画面、运行日志、缓存和虚拟环境均未随仓库分发。请在目标机重新建立登录和标定。
- 本次发布只做离线验证。未向工控机安装、上电、执行抓取或试动。不要把网页停止按钮当作实体急停。

## 来源

抓取参考 [Heatmap-grasp d746a4e](https://github.com/ldy2310399435/Heatmap-grasp/tree/d746a4e7121e07c4361901240543d968248813e6)。第三方组件包括 [SAM 2](https://github.com/facebookresearch/sam2)、[HGGD](https://github.com/THU-VCLab/HGGD/tree/69580ffefc70247e982f08f3d80d619561919b5e)、[GraspNet](https://github.com/graspnet/graspnet-baseline)、[cuRobo](https://github.com/NVlabs/curobo/tree/v0.9.0)、FCL、libccd、Eigen 和设备 SDK。依赖、模型、权重保留各自授权条件，分发前请核对许可。
