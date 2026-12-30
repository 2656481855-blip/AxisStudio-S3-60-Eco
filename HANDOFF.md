# AxisStudio 换上位机交接指南

适用范围为 Windows 上位机换新，沿用原工控机、S3-60 Eco、腕部 D435i 和重新安装后的 C50。工控机上保留原服务。本次换机不需要写入工控机或重新安装控制器。换过相机、夹爪、支架、关节零位或机器人时，先重新核实模型和标定，不能照搬旧机参数。

**先保留旧机。** 新机离线验收时网线可不接。只保留一台上位机连接同一台机器人，避免两台电脑同时使用同一个地址。旧机在新机验收完成前不要清盘。

## 一、旧机交付物

| 内容 | 从哪里取得 | 用途与边界 |
| --- | --- | --- |
| 工作台与源码 | 本仓库或交接目录中的 Git bundle | Windows 网页和视觉服务、WSL 规划入口、控制器源码、模型、测试。默认不带工位文件 |
| 三份模型权重 | [公开 Release](https://github.com/2656481855-blip/AxisStudio-S3-60-Eco/releases/tag/v1.0.0-curobo) 或本地 AxisStudio-weights.zip | 二选一，均用 [weights.json](weights.json) 校验 |
| AxisStudio.station.zip | 旧机私下拷贝 | 当前 TCP、相机库及样本、关节补偿清单与三个 WSL 本地校验和规划程序。内含工位照片，勿传 GitHub |
| 点位与程序 | 旧机网页“程序编排 → 导出” | 将 S3-60-Eco-示教程序.json 私下拷到新机，在同页“导入”。导入前备份目标浏览器已有工程 |
| 其他工具、TCP 标定草稿 | 旧机原浏览器，见下文 | 工具库、标定草稿均存浏览器。当前生效的 TCP 在迁移包内，可与浏览器库分开恢复 |
| SSH 身份 | 新机按工位管理要求配置 | 不复制旧机私钥、浏览器用户目录、AskPass.exe 或 credential.bin。工控机地址和主机指纹由现场管理员确认 |

不迁移挂起指令、旧规划、运行会话、实时相机画面、虚拟环境、日志。历史多视角实验数据另存于旧机 SpeedJog/vision/multiview_groups，不影响新机从头采集。

### 需要重新打包时

若收到最新的工位包，可跳过。旧机停止采集与操作后，从本仓库根目录运行。交接脚本可读取仓库之外的实际部署目录。输出文件使用未占用的新名字。打包后如果又改了工具或标定，应重新导出。

~~~powershell
$old = Read-Host '原机正在使用的 SpeedJog 文件夹绝对路径'
python -B -X utf8 tools/station_transfer.py export ..\AxisStudio.station.zip --speed "$old"
Get-FileHash ..\AxisStudio.station.zip -Algorithm SHA256
~~~

脚本只适用于本工位的联合标定配置。校验失败或相机补偿与 robot_frame.json 不一致时，保留原机，找出配套版本。勿单改 JSON、删除清单或混用其他机器的三个程序。哈希只证明文件一致，无法证明远端运行的版本。校验清单请经可信渠道交接。

### 浏览器工具库

只需当前工具时，检查新机“TCP 标定”页上方当前工具。如需查看或编辑库中全部工具，在旧浏览器用“导出工具”逐个留档。单工具 JSON 供核对和手动录入。要完整保留采样点、标定来源和工具编号，可以用以下方法批量迁移。

1. 旧机在原浏览器配置下打开 http://127.0.0.1:8786/calibration 。在开发者工具的“应用 → 本地存储”选择该源。分别复制下表对应键的**完整值**，按 UTF-8 存成独立文本文件。没有该键则跳过。不要复制其他站点的数据。
2. 新机先按后文启动本机服务。在同一地址、同一浏览器配置的本地存储中新增对应键，粘贴原值。若键已存在，先另存新机的值，禁止直接覆盖未备份内容。关闭其他工作台标签再刷新。
3. 核对工具名、XYZ、最大净开口及是否已应用。恢复列表不会自动切换当前工具。速度倍率在新机重新确认，不自动恢复旧倍率。

| 键名 | 内容 |
| --- | --- |
| axis.speedjog.s360eco.tools.v1 | 全部自定义工具、样本和内置开口 |
| axis.speedjog.s360eco.tcp-calibration.v1 | 当前 TCP 标定草稿 |
| axis.speedjog.s360eco.program.v1 | 点位和程序，优先用界面导入导出 |

## 二、新机 Windows 准备

建议使用本地 NTFS 短路径，例如 D:\Robot。安装 Git、Python 3.11（带 py 启动器）、Node.js、Windows OpenSSH 客户端和 WSL 2。用 GPU 推理时准备支持 WSL 的 NVIDIA 驱动。发行版名称需为 Ubuntu-24.04。下文 PowerShell 命令都从仓库根目录运行，另有说明的除外。

~~~powershell
git clone https://github.com/2656481855-blip/AxisStudio-S3-60-Eco.git
Set-Location AxisStudio-S3-60-Eco
git rev-parse HEAD
wsl.exe -l -v
node --version
py -3.11 -m venv .venv-check
$py = (Resolve-Path .\.venv-check\Scripts\python.exe).Path
& $py -m pip install numpy scipy pyyaml "opencv-python>=4.8"
& $py -B -X utf8 tools/check_offline.py
~~~

若用离线源码，在交接目录执行 `git clone .\AxisStudio.bundle AxisStudio-S3-60-Eco` 代替第一条。核对提交号。首次检查应在恢复工位包前完成。检查覆盖标定、掩膜、抓姿、轨迹、工具和多视角交互，不使用实体相机、工控机或 GPU 模型。依赖环境仍需另行安装。

### 三份权重

若已取得 AxisStudio-weights.zip，从仓库根目录运行 `Expand-Archive ..\AxisStudio-weights.zip -DestinationPath .`。也可直接执行以下匿名下载和校验命令。已存在文件只校验，不会覆盖。

~~~powershell
$ErrorActionPreference = 'Stop'
$dir = '.model-tools/checkpoints'
New-Item -ItemType Directory -Force -Path $dir | Out-Null
$base = 'https://github.com/2656481855-blip/AxisStudio-S3-60-Eco/releases/download/v1.0.0-curobo'
$weights = Get-Content weights.json -Raw | ConvertFrom-Json
foreach ($item in $weights.PSObject.Properties) {
    $f = Join-Path $dir $item.Name
    if (!(Test-Path -LiteralPath $f)) {
        curl.exe -fL --retry 3 -o "$f" "$base/$($item.Name)"
        if ($LASTEXITCODE) { throw "下载失败 $f" }
    }
    if ((Get-FileHash -LiteralPath $f).Hash -ne $item.Value) { throw "文件校验失败 $f" }
    Write-Output "OK $f"
}
~~~

再按 [SETUP 第 1 节](SETUP.md) 创建独立的 .venv-sam2-gpu。Windows 侧的网页 Python 和 SAM Python 是两个解释器。SAM 解释器必须能同时加载 torch、相机 SDK 和 OpenCV。相机 USB 接上位机，安装驱动后关闭占用相机的 Viewer。仅枚举设备可运行

~~~powershell
.\.venv-sam2-gpu\Scripts\python.exe -c "import pyrealsense2 as rs, torch; print(torch.cuda.is_available()); print([d.get_info(rs.camera_info.serial_number) for d in rs.context().query_devices()])"
~~~

## 三、新机 WSL 与规划环境

从仓库根目录运行 `wsl.exe -d Ubuntu-24.04`，进入 Bash 后确认 `pwd` 对应同一个仓库。用 `id -un` 确认默认用户。不要把旧电脑的虚拟环境直接复制到新的主目录。

1. 按 [SETUP 第 2 节](SETUP.md) 安装 ROS 2 Jazzy、MoveIt 2、CUDA Toolkit 12.8 及构建依赖，执行 prepare_wsl.py 与 colcon build。**恢复旧机配套程序时跳过 bash tools/build_local.sh。** 该脚本生成通用程序，无法替代已补偿版本。
2. 按 SETUP 第 3 节分别安装 GraspNet、HGGD、cuRobo。新显卡的算力可能不同，使用本机 `torch.cuda.get_device_capability()` 输出设置扩展编译参数。各自完成第 3 节的导入测试。WSL 中移动过仓库需再运行 `python3 cuRobo/prepare.py` 更新绝对路径。
3. 在 WSL Bash 中检查三套环境。每行都应能看到显卡。只通过 CUDA 探测不能证明模型推理、场景碰撞或 ROS 规划正常。

~~~bash
nvidia-smi
nvcc --version
for py in "$HOME/ESTUN_ros_ws/deploy/gpu/bin/python" "$HOME/venvs/hggd/bin/python" "$HOME/venvs/curobo/bin/python"; do
    "$py" -c 'import torch; print(torch.__version__, torch.cuda.is_available(), torch.cuda.get_device_name(0))'
done
source /opt/ros/jazzy/setup.bash
source ~/ESTUN_ros_ws/install/setup.bash
ros2 pkg prefix s360eco_description
ros2 pkg prefix s360eco_moveit
~~~

WSL 用户名默认经 id -un 读取。识别失败可在启动前在 PowerShell 设置 `$env:AXIS_WSL_USER = '实际用户名'`。规划使用 ROS_DOMAIN_ID=52 和本机通信，启动脚本见 [start_hggd_plan_worker.sh](SpeedJog/vision/start_hggd_plan_worker.sh)。

## 四、恢复与本地验收

把私下交接的 AxisStudio.station.zip 放到仓库的上一层，先对照旧机独立记录的 SHA256。恢复会写入新检出的 SpeedJog/bin 和 SpeedJog/run，两目录已存在时脚本退出。不要删除已有工位，用新目录重做。只对可信来源的包执行恢复，其中含 Linux 可执行文件。

~~~powershell
$py = (Resolve-Path .\.venv-check\Scripts\python.exe).Path
Get-FileHash ..\AxisStudio.station.zip -Algorithm SHA256
& $py -B -X utf8 tools/station_transfer.py check ..\AxisStudio.station.zip
if ($LASTEXITCODE) { throw '工位校验失败' }
& $py -B -X utf8 tools/station_transfer.py restore ..\AxisStudio.station.zip
if ($LASTEXITCODE) { throw '恢复失败' }
wsl.exe -d Ubuntu-24.04 --exec chmod +x SpeedJog/bin/check_program_upload SpeedJog/bin/check_segment SpeedJog/bin/program_planner
$env:Path = "$(Split-Path $py);$env:Path"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\SpeedJog\web\Start-SpeedJog.ps1 -CheckOnly
powershell.exe -NoProfile -ExecutionPolicy Bypass -File .\SpeedJog\web\Start-SpeedJog.ps1 -NoObserve -NoOpen
Invoke-RestMethod http://127.0.0.1:8786/health
~~~

确认 app 为 SpeedJog、automatic_motion_connect 与 automatic_observe 为 false。若启动器复用已运行的服务，参数不会改变原进程。旧机 8786 启动较慢时先查 health 和日志。启动器调用 PATH 的 python.exe，重新打开 PowerShell 需重设上面的 Path。在新机长期使用可将下列内容保存为仓库根目录的“打开工作台.cmd”，再创建指向它的桌面快捷方式。

~~~bat
@echo off
cd /d "%~dp0"
set "PATH=%~dp0.venv-check\Scripts;%PATH%"
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0SpeedJog\web\Start-SpeedJog.ps1" -NoObserve
~~~

| 页面 | 需要核对的结果 |
| --- | --- |
| [TCP 标定](http://127.0.0.1:8786/calibration) | 上方当前工具和旧机一致，XYZ 单位为 mm。缺省 46 mm 仅是老记录兼容值。录入完全张开时两内侧净距，点“保存开口 → 应用工具”。切换后重新生成抓姿 |
| [视觉标定](http://127.0.0.1:8786/camera) | 摄像头序列号、分辨率、相机库选中项和补偿来源与旧机一致。不要对已在 robot_frame 生效的补偿重复叠加 |
| [程序编排](http://127.0.0.1:8786/program) | 恢复工程后检查点位、每块速度和程序内容，暂不执行 |
| [视觉抓取](http://127.0.0.1:8786/vision) | 确认相机出图。具备新鲜实测数据后，冻结、分割、选择目标，切换两模型，检查上限、候选、HGGD 热力图。仅检查规划时不要点执行或一键补拍 |

## 五、同一工控机的连接与放行

1. 先断开旧机。专用有线口按现场设置为 192.168.10.20/24。原工控机是 192.168.10.10。不要改 EtherCAT 口。用 `Get-NetIPAddress -AddressFamily IPv4` 检查本机地址，再用 `Test-NetConnection 192.168.10.10 -Port 22` 看 SSH 是否可达。只有 IPv6 链路本地地址时，先由现场管理员核对工控机网络。
2. SSH 用户及目录见 [relay.py](SpeedJog/web/relay.py)。请管理员在新机建立登录方式并独立核对工控机 SSH 指纹。程序指定 -F none、绑定源地址并严格核验主机。依赖自定义 SSH 别名的配置不会自动生效。以下仅查询身份与文件摘要，不启动远端程序。

~~~powershell
ssh.exe -T -F none -b 192.168.10.20 -o StrictHostKeyChecking=yes seuauto@192.168.10.10 "cd /home/seuauto/1009/AxisSpeedJog_20261222 && id -un && sha256sum axis_speed_jog ipc_link.py"
(Get-Content .\SpeedJog\bin\robot_frame.json -Raw -Encoding UTF8 | ConvertFrom-Json).sha256.axis_speed_jog
(Get-FileHash .\SpeedJog\web\ipc_link.py).Hash
~~~

3. 哈希不符先核对部署记录、版本及换行。不要覆盖远端文件。通过“连接实测”先确认六轴反馈连续、状态和工具参数与现场相符。health 返回正常仅表示网页后端在线。相机连接不会提供机器人关节数据。
4. **实机前必须由现场负责人核实机械限位、线缆、工作空间和急停条件。** [model_config.hpp](AxisJog/model_config.hpp) 中的 2000 rad 是数值范围，cuRobo 模板中的宽角度范围也不能当机械限位。多视角补拍的 90° 约束不覆盖其他运动。厂家 STL 校验无法核实现场新增障碍物和改装夹指。新设备或工位未经校核时只做离线验证。
5. 当前 C50 在 [relay.py](SpeedJog/web/relay.py) 通过 GRIPPER_WIRE_COMMAND 反向映射，手动与视觉共用。最大开口参数控制候选，不改变实际夹爪行程和碰撞网格。现场许可后由操作员在空载、有人看护、可急停的条件下低速分项验证开合方向、TCP、单视角规划，再单独验证接近和多视角。自动补拍会移动机械臂。不要直接执行迁移前保存的路径。
6. 在验收前不卸载旧机。需回退时先由现场操作员停稳并按现场流程退出新机控制，断开新机有线连接，再恢复旧机。回退时同时恢复配套的程序、补偿、相机库与工具。

## 六、排查入口与后续开发

| 症状或任务 | 首查文件与操作 |
| --- | --- |
| 网页打不开或版本不对 | SpeedJog/web/relay.stderr.log、launch-error.txt、Get-NetTCPConnection -LocalPort 8786。检查 PATH 与占用进程，勿强杀正在操作的服务 |
| 相机可见，分割失败 | SpeedJog/vision/runtime/最新会话/camera.log，核对 AXIS_SAM_PYTHON、SAM 权重和 GPU。相机库在 SpeedJog/run/camera_calibration |
| 抓姿为空 | 同目录 grasp.log 或 hggd.log。核对目标深度、掩膜、净开口和实测关节。GraspNet 检查目标截面是否容纳收窄后的夹爪，HGGD 按相同上限过滤，两者候选数可不同 |
| 多视角与配准 | SpeedJog/vision/multiview.py、view_registration.py、SpeedJog/web/vision_service.py。先核对手眼与补偿。单独核对原始深度，再看配准结果 |
| 有抓姿但没有路径 | planner.log、SpeedJog/run/hggd-planner、SpeedJog/vision/hggd_plan_worker.py、cuRobo/solver.py。检查 ROS 环境、返回路径、逆解、碰撞及三个程序与补偿是否匹配 |
| 工具参数或开合方向 | SpeedJog/web/tcp_calibration.js、relay.py、SpeedJog/vision/tcp_profile.py、graspnet_bridge.py 和 hggd_worker.py |
| 从源码重建补偿版本 | 单独的构建副本执行 SETUP 第 2 节，再在 WSL 运行 `python3 SpeedJog/tools/build_frame_bundle.py SpeedJog/build/rebuild/bin --library /实际路径/library.json`，目标需为新目录。仅构建，先核对偏置和二进制，勿直接覆盖运行环境 |

**验收记录建议**　记下 Git 提交号、工位包摘要、显卡与驱动、WSL 用户、相机序列号、当前工具与开口、远端程序摘要、离线测试结果。把单视角、双模型、只读反馈和实机验证分开记录。保留在工位本地。
