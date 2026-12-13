# 第二阶段：Ubuntu 22.04 / ROS 2 Humble / Gazebo Fortress 操作手册

这份代码包用于把已经训练好的 DiffPhysDrone 策略放入另一套仿真进行闭环测试。Windows 上的训练可以继续；在 VMware 中先搭建仿真、检查深度和悬停。策略在 Ubuntu 使用 CPU 推理，不需要安装 NVIDIA 驱动、CUDA Toolkit 或 `quadsim_cuda`。

当前状态：已提供实现与可执行命令，尚未在你的 Ubuntu 虚拟机中编译和运行。已完成 Windows CPU 上的 6 项接口测试，以及作者网络对独立适配器的 24 帧合成输入与重置对拍（最大状态误差 2.38e-7、隐藏状态误差 5.96e-8、加速度误差 2.91e-10）。测试使用临时合成权重，已清理，不代表已训练策略的飞行表现。Gazebo 的深度渲染、C++ 插件编译、单机瞬态和六机结果都需要逐步验收。不能把代码交付当成论文结果已经复现。

## 一张线型图：先做什么、得到什么

```mermaid
flowchart LR
 A[确认22.04和Humble] --> B[检查VMware图形与安装Fortress]
 B --> C[复制代码到Ubuntu本地目录]
 C --> D[CPU Python环境与colcon编译]
 D --> E[无权重单机悬停+深度验收]
 E --> E2[碰撞传感链和三轴响应]
 E2 --> F[导出权重并做数值对拍]
 F --> G[单机策略闭环]
 G --> H[两机双向穿门]
 H --> I[六机双向穿门及结果记录]
```

每一格都是停止检查点。上一步没有通过，就先修复该步。第一阶段的 `checkpoint0004.pth` 是完整训练的最终权重；较早已完成保存的 `checkpoint0000.pth` 可用于接口排查，但最终结论要记录具体检查点。不要复制正在写入的权重，不用随机权重冒充已训练策略。

## 0．终端和环境约定

下面所有命令都在 **Ubuntu 的 Bash 终端**执行，除注明“Windows”者。它们不是 PowerShell 命令。

使用一个 Ubuntu 工作区：

```text
~/diffphys_ws/
├── src/diffphys_sim/      ROS 2 包
├── tools/                环境检查
├── README.zh-CN.md
├── build/                colcon 自动生成
├── install/              colcon 自动生成
└── log/                  colcon 自动生成
```

运行产物放在 `~/diffphys_runs/`，权重放在 `~/diffphys_models/`。Windows 上的 `.venv`、`.pyd`、CUDA 编译产物都不复制到 Ubuntu。

本文选择与现有 Ubuntu 22.04 / Humble 配套的 Gazebo Fortress。Fortress 的官方支持周期已于 2026 年 9 月结束；此处是为了复用你已有系统的固定复现环境，不把它称为当前长期维护栈。Humble 与 Fortress 软件包是否仍在你的仓库可下载，必须在第 2 步核查。无需为了此流程立即升级 Ubuntu。

## 1．确认实际版本

打开 Ubuntu 终端，执行：

```bash
lsb_release -ds
ls /opt/ros
source /opt/ros/humble/setup.bash
printf 'ROS_DISTRO=%s\n' "$ROS_DISTRO"
ros2 --help
systemd-detect-virt
```

预期：Ubuntu 22.04、`/opt/ros/humble`、`ROS_DISTRO=humble`，能显示 `ros2` 帮助。VMware 检测可能显示 `vmware`。

如果 `/opt/ros` 中没有 `humble`，或 `ros2` 无法启动，停在这里，记录真实版本。不能仅因系统是 22.04 就假定当前已安装 Humble。

## 2．先检查 VMware 图形，再安装仿真依赖

VMware 通常没有 NVIDIA CUDA，但可通过虚拟图形或软件渲染运行 Gazebo。深度相机需要 Gazebo 的图形渲染功能，窗口能打开并不等于深度传感器可用。

Windows 主机正在训练时，不修改其 GPU 驱动。若要调整 VMware 的“加速 3D 图形”、虚拟 CPU 或内存，应先正常关闭 Ubuntu 虚拟机。资源按主机剩余量分配，避免虚拟机与训练抢占过量内存。

在 Ubuntu 中：

```bash
sudo apt update
sudo apt install -y mesa-utils

glxinfo -B
apt-cache policy ros-humble-ros-gz libignition-gazebo6-dev
```

查看渲染器信息并保存。`llvmpipe` 表示软件渲染，性能可能较低；它不是 CUDA，不能据此认定一定不能运行。

两项软件包都有候选版本时再安装：

```bash
sudo apt install -y \
  ros-humble-ros-gz \
  libignition-gazebo6-dev \
  ros-humble-rclcpp \
  ros-humble-rclpy \
  ros-humble-geometry-msgs \
  ros-humble-nav-msgs \
  ros-humble-sensor-msgs \
  ros-humble-std-msgs \
  ros-humble-launch-ros \
  ros-humble-ament-cmake-python libeigen3-dev \
  python3-colcon-common-extensions \
  python3-venv python3-pip \
  build-essential cmake
```

检查：

```bash
ign gazebo --versions
ros2 pkg prefix ros_gz_sim
ros2 pkg prefix ros_gz_bridge
```

预期能找到 Gazebo Sim **6.x（Fortress）**和两个 ROS 桥接包。Fortress 常用可执行命令是 `ign gazebo`，不要照抄 Harmonic 的 `gz sim` 命令。

如果 `apt-cache policy` 没有候选版本，先修复 Humble 的软件源或选择能够提供这套软件包的环境，不安装另一代 Gazebo 来凑齐包名。

## 3．把代码包复制到 Ubuntu 本地磁盘

Windows 中的 `stage2_ros2` 是完整工作区源码包。可用 VMware 共享目录或文件复制传进 Ubuntu。

如果使用共享目录，先列出实际名称：

```bash
ls /mnt/hgfs
```

找到共享的 `stage2_ros2` 文件夹，在文件管理器中将其复制为 Ubuntu 的 `~/diffphys_ws`。或者把下面路径中的 `实际共享名` 替换成你看到的名称：

```bash
mkdir -p "$HOME/diffphys_ws"
cp -a "/mnt/hgfs/实际共享名/stage2_ros2/." "$HOME/diffphys_ws/"
```

检查源码确实到位：

```bash
cd "$HOME/diffphys_ws"
test -f src/diffphys_sim/package.xml && echo 'ROS package found'
test -f src/diffphys_sim/CMakeLists.txt && echo 'CMake project found'
```

在 Ubuntu 的本地目录中编译。不要直接在 `/mnt/hgfs` 中运行 `colcon build`，共享文件系统的权限和链接行为容易造成额外问题。后续若 Windows 包有修订，复制更新的源码即可，不要覆盖已生成的结果和权重。

## 4．建立兼容 ROS 2 的 CPU 推理环境

Humble 的 Ubuntu 二进制包使用系统 Python 3.10。因此这里使用 Ubuntu 的 `python3`，不复制 Windows Python 3.11 环境。

```bash
python3 --version
python3 -m venv --system-site-packages "$HOME/venvs/diffphys-ros"
source "$HOME/venvs/diffphys-ros/bin/activate"
source /opt/ros/humble/setup.bash

python -m pip install --upgrade pip
python -m pip install torch==2.7.1 --index-url https://download.pytorch.org/whl/cpu
python -m pip install 'numpy<2' PyYAML
```

使用 `--system-site-packages` 是为了让环境能访问 apt 安装的 ROS 2 Python 组件。

检查：

```bash
python - <<'PY'
import sys
import torch
import rclpy
import numpy
print('Python:', sys.version)
print('PyTorch:', torch.__version__)
print('NumPy:', numpy.__version__)
print('ROS Python import PASSED')
PY
```

预期没有导入异常。CPU 版 PyTorch 的 `torch.cuda.is_available()` 为 False 正常，本阶段无需 CUDA。

## 5．编译 ROS 2 包

先在源码目录记录环境检查结果：

```bash
cd "$HOME/diffphys_ws"
bash tools/preflight.sh | tee preflight.log
```

在已激活上一步环境的终端：

```bash
cd "$HOME/diffphys_ws"
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select diffphys_sim \
  --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
ros2 pkg prefix diffphys_sim
```

通过条件：colcon 总结显示 `1 package finished`，包前缀指向 `~/diffphys_ws/install/diffphys_sim`。若有 `failed`，保留 `log/latest_build`，先看第一个具体错误。

新开终端时，统一先执行：

```bash
source /opt/ros/humble/setup.bash
source "$HOME/venvs/diffphys-ros/bin/activate"
source "$HOME/diffphys_ws/install/setup.bash"
export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
```

编译成功只证明插件和脚本可以安装；第 6 步才检查虚拟机中的传感器与动力学。

## 6．没有训练权重也能做：单机悬停和深度检查

先启动 60 秒仿真时间的单机悬停：

```bash
ros2 launch diffphys_sim scene.launch.py \
  agents:=1 mode:=hover gui:=true duration:=60 \
  run_dir:="$HOME/diffphys_runs/hover_01"
```

这一步使用诊断控制模式，不加载神经网络。初始飞机已在空中，预期能保持附近高度；它不是起飞或导航策略。默认预留 5 秒仿真时间启动，`start_time:=10` 可增加预留时间，但这只是启动等待，不是进程就绪屏障。

另开终端，执行第 5 步的环境初始化，再检查：

```bash
ros2 run diffphys_sim check_streams.py --ros-args -p agent:=uav_0
ros2 topic list
ros2 topic hz /uav_0/depth/image
ros2 topic echo /uav_0/depth/camera_info --once
ros2 topic echo /uav_0/odom --once
```

预期探针在 45 秒墙钟内显示 `STREAM CHECK PASSED`，检查至少 5 张有效图像和本机 odom。随后检查：

- 深度话题持续有消息；名义传感器频率 15 Hz 是**仿真时间**频率，在运行慢于实时的虚拟机上，按墙钟测到的频率可以低于 15 Hz。
- 深度分辨率为 64×48，米制纵深；需要实际确认图像有效，而不只是话题名称存在。`camera_info` 人工核对 width=64、height=48，焦距 fx/fy 约 39.024 像素（64/(2×0.82)）。当前探针不会自动验收相机内参，必须完成这一人工检查。
- 本机 odom 含有限位置、姿态和速度。
- 飞机没有持续坠落、翻滚或剧烈发散；`result.json` 的 `hover_max_drift` 不超过 0.15 m，状态为 `hover_complete`。超出时应为 `hover_unstable`，先调整/诊断刚体控制。
- 运行目录生成 `scene.json`、`world.sdf`、`trace.csv`、`actuator.jsonl`、`result.json`，检查是否出现传感器或命令故障。策略模式另写每机 `uav_i_policy.csv`。

终端打印 `RESULT ...` 后，这一回合的评估已经结束；按 **Ctrl+C** 关闭本次 launch，再启动下一回合。不要同时启动两个使用相同话题名的场景。`run_dir` 必须是新目录或空目录，重试使用 `hover_02` 等新名称。

若 Gazebo 启动后黑屏、崩溃或深度没有消息，先单独排查 VMware 图形。在新一轮运行前可尝试在启动终端设置：

```bash
export LIBGL_ALWAYS_SOFTWARE=1
```

再用新的输出目录重试。软件渲染可能很慢，`gui:=false` 可以减少界面开销，但深度相机仍然需要图形渲染，不能因此绕过传感器验收。若软件渲染也不能稳定产生深度，本虚拟机暂不适合执行第二阶段，应换能运行相机渲染的 Linux 环境；不要用常数深度替代后宣称测试通过。

## 6b．验证碰撞链和三轴执行响应

先关闭上一轮 launch。进行一次专门的落地接触试验：

```bash
ros2 launch diffphys_sim scene.launch.py \
  agents:=1 mode:=contact_probe gui:=true duration:=3 \
  run_dir:="$HOME/diffphys_runs/contact_01"
```

此模式从约 0.5 m 高度释放球形机体，不施加推力。预期落地后得到 `RESULT collision`，`result.json` 的 `contact_sensor_events` 包含 `uav_0`。此测试关闭了几何高度兜底，必须从 Gazebo 接触传感器经插件传到 ROS 才能通过。超时没有接触事件应记基础设施故障。注意：在这项诊断中，`collision` 是我们特意制造并期望被检测的结果。

按 Ctrl+C 关闭后，分别对 x/y/z 轴执行探针。每次使用新的目录，上一轮结束后再启动下一轮：

```bash
ros2 launch diffphys_sim scene.launch.py \
  agents:=1 mode:=probe probe_axis:=x gui:=true duration:=8 \
  run_dir:="$HOME/diffphys_runs/probe_x_01"
```

再分别把 `probe_axis:=x` 改为 `y` 和 `z`，输出目录相应改为 `probe_y_01` 和 `probe_z_01`。

探针在任务开始后先保持 2 秒零净加速度，随后 1 秒 +0.5 m/s²、1 秒 -0.5 m/s²，再归零。`probe_complete` 只表明序列跑完，还必须分析 `trace.csv` 和 `actuator.jsonl`：

- 实际动作生效时刻应与预定时刻相差不超过一个物理步（1/240 s 加数值容差）。
- 正负命令产生正确方向的速度变化，零命令时没有重力重复补偿导致的持续升降。
- 看姿态瞬态、推力及力矩饱和计数。速度日志为机体系，计算世界加速度时先使用同帧四元数转到世界系，再对时间求差；不要直接对机体系速度作差。
- 在闭环之前，固定质量、惯量、姿态增益和限幅，保存此次响应曲线。当前增益未经你的虚拟机实测，不能仅凭代码中存在控制器就假设响应已匹配训练模型。

三轴回合完成后，运行提供的分析工具：

```bash
cd "$HOME/diffphys_ws"
python tools/analyze_probe.py "$HOME/diffphys_runs/probe_x_01" --axis x
python tools/analyze_probe.py "$HOME/diffphys_runs/probe_y_01" --axis y
python tools/analyze_probe.py "$HOME/diffphys_runs/probe_z_01" --axis z
```

它会把同帧机体速度转到世界系再差分，报告正负阶段平均加速度、与命令的误差、实际施力时间误差、力矩饱和计数和 `axis_signs_correct`。检查三轴符号均正确，且指令生效时间误差在一个物理步内。此工具没有把“幅值和瞬态已经与训练完全一致”作为自动通过结论；这些仍须结合输出逐项确认，尤其不能忽略大的轴向误差或持续饱和。

探针失败则先解决时序和刚体响应，不把责任直接归给神经网络策略。把这三组输出和日志交给主流程分析后再决定是否进入策略飞行。

## 7．从 Windows 导出权重与参考序列，再在 Ubuntu 对拍

Windows 正式训练会保存 `checkpoint0000.pth` 到 `checkpoint0004.pth`。选择已经保存完毕的检查点；最终评价用最终选定的权重并记录来源。以下只读取文件，在 CPU 上导出，不调用训练 CUDA 环境，不修改正在训练的文件。

**Windows PowerShell：**

```powershell
$projectReal = "D:\PaperWriting&Learning\DiffPhysDroneTop\DiffPhysDrone"
$stage2 = "D:\PaperWriting&Learning\DiffPhysDroneTop\stage2_ros2"
$python = "D:\DevTool\venvs\diffphys-cu128\Scripts\python.exe"
```

先找到本次实际训练目录中的 `checkpoint0004.pth`，用完整路径替换下一行中的 `full_你的训练时间`，不能原样使用占位文字：

```powershell
$checkpoint = Join-Path $projectReal "training_runs\full_你的训练时间\checkpoint0004.pth"
Test-Path -LiteralPath $checkpoint
```

确认输出 True、该轮保存已完成后，指定一个尚未存在的导出目录：

```powershell
$bundle = Join-Path $stage2 "policy_bundle_final"
& $python "$stage2\tools\export_policy_bundle.py" `
  --source-model "$projectReal\model.py" `
  --checkpoint $checkpoint `
  --out $bundle
```

预期生成：

```text
policy_bundle_final/
├── policy.pth       可在CPU上加载的参数
├── source_model.py  导出时使用的作者网络源码
├── reference.npz    固定多帧输入和中间结果
└── manifest.json    哈希、版本、接口参数
```

这是**合成输入的数值参考**，没有飞行成绩。它检查相同输入下训练网络与部署适配是否一致，不能替代后面的飞行测试。

通过共享目录把整个 `policy_bundle_final` 复制到 Ubuntu 的 `~/diffphys_models/policy_bundle_final`。**Ubuntu Bash：**

```bash
mkdir -p "$HOME/diffphys_models"
```

可用文件管理器复制，也可按实际共享路径执行 `cp -a`。复制完成后：

```bash
source /opt/ros/humble/setup.bash
source "$HOME/venvs/diffphys-ros/bin/activate"
cd "$HOME/diffphys_ws"
python tools/verify_policy_bundle.py \
  --bundle "$HOME/diffphys_models/policy_bundle_final"
```

通过条件：哈希一致，24 帧的预处理输入、10 维状态、GRU、6 维输出和世界加速度在设定数值容差内一致，并且隐藏状态重置检查通过。如果对拍失败，停止闭环测试，先核对导出文件完整性、网络版本和适配器。

后续 launch 使用：

```text
~/diffphys_models/policy_bundle_final/policy.pth
```

`.pth` 参数可跨 Windows/Linux 和 GPU/CPU 加载；Windows `.pyd` 扩展不复制。第二阶段仅运行网络前向，不导入 `env_cuda.py` 或 `quadsim_cuda`。

## 8．单机策略闭环

通过单机悬停、有效深度与权重准备后：

```bash
ros2 launch diffphys_sim scene.launch.py \
  agents:=1 mode:=policy gui:=true duration:=20 speed:=2.0 \
  checkpoint:="$HOME/diffphys_models/policy_bundle_final/policy.pth" \
  run_dir:="$HOME/diffphys_runs/policy_1_01"
```

加载器必须严格匹配 `Model(10,6)` 的参数。若尺寸或键不匹配，停止运行，不允许随机初始化未匹配层继续飞行。实际输入包含本机深度、自身速度和姿态、自己的目标，网络输出 6 个值再按作者方式转成世界系净加速度。

本次应先观察单机能否保持稳定、朝目标运动并穿过门。读取本次 `result.json` 和 `trace.csv`。若单机都不稳定，不扩展到六机，应先检查坐标方向、深度值、指令延迟和刚体响应。

## 9．两机，再到六机

先两机：

```bash
ros2 launch diffphys_sim scene.launch.py \
  agents:=2 mode:=policy gui:=true duration:=20 speed:=2.0 \
  checkpoint:="$HOME/diffphys_models/policy_bundle_final/policy.pth" \
  run_dir:="$HOME/diffphys_runs/policy_2_01"
```

两机均有独立深度、odom、GRU 状态和执行插件。确认能感知对方、目标在门两侧，检查接触和超时记录。

再六机：

```bash
ros2 launch diffphys_sim scene.launch.py \
  agents:=6 mode:=policy gui:=true duration:=20 speed:=2.0 \
  checkpoint:="$HOME/diffphys_models/policy_bundle_final/policy.pth" \
  run_dir:="$HOME/diffphys_runs/policy_6_01"
```

六机成功条件包括：每架沿指定方向经过真实门洞、在任务截止前进入各自目标 1.2 m 范围、整队完成前无碰撞。已经到达的飞机继续保留在世界中并参与接触检查。任何相机/状态/命令故障须记为失败或基础设施故障，不因为控制器退回悬停而计为成功。

先将固定场景跑通，再冻结参数与权重，对不同种子和 2.0/2.5 m/s 两档速度试验。单次成功不能代表稳定复现论文结果。调试与正式评价使用不同输出目录，所有失败均保留。

## 10．冻结参数后运行正式评价并汇总

只有前面的固定场景调试和接口检查通过后才做这一步。固定同一份权重、场景尺寸、控制参数和 duration。`seed:=0` 是无扰动调试场景；正式采用 seed 1–10，起点在边长 0.1 m 的立方体内扰动。两档速度共用同一组种子，分别运行 2.0 和 2.5 m/s，总计 20 回合。

例如第一回合：

```bash
ros2 launch diffphys_sim scene.launch.py \
  agents:=6 mode:=policy gui:=false duration:=20 speed:=2.0 seed:=1 \
  checkpoint:="$HOME/diffphys_models/policy_bundle_final/policy.pth" \
  run_dir:="$HOME/diffphys_runs/formal/v20_seed01"
```

每次看到 `RESULT ...` 后按 Ctrl+C 关闭全部节点，再运行下一回合。先依次改 `seed:=2` 至 `seed:=10`，目录相应为 `v20_seed02` 至 `v20_seed10`；再把速度改成 `2.5`，种子仍为 1–10，目录为 `v25_seed01` 至 `v25_seed10`。无GUI仍需要深度渲染。不要为失败回合删除目录；基础设施故障后的重试另建目录并保留原记录。

完成后：

```bash
cd "$HOME/diffphys_ws"
python tools/summarize_runs.py "$HOME/diffphys_runs/formal"
```

汇总按机数、速度和权重 SHA-256 分组，输出成功/碰撞/超时/基础设施故障等数量、有效回合成功率与 Wilson 95% 区间，并同时输出全部已记录回合的成功比例。重复种子或重试会告警，不能把它们作为独立样本扩大试验次数。

本场景为自建门框和球体模型；报告时同时公开 `scene.json`、权重哈希和模型差异，不直接把结果标为论文原场景复现分数。论文图 3d 的结果仅作背景参照。

## 实现边界和需要检查的三个接口

1. **相机与状态。** 作者的 64×48 光轴深度裁剪到 0.3–24 m，经过 `3/d-0.6` 与 4×4 最大池化。状态共 10 维：航向系本机速度、航向系目标速度、机体到世界旋转矩阵第 3 行、余量。Gazebo 的机体速度要转换到世界系后再投影。
2. **时间。** 训练先取深度与目标向量，再推进一步取速度/姿态，第 j 个输出延迟到第 j+2 个时槽执行。首版部署是带时间戳和队列的流式近似，实际传感器采样、推理和命令延迟必须记录。场景默认目标实时率为 0.2，给 CPU 推理和消息传递更多墙钟时间；60 秒仿真预计需要约 5 分钟墙钟，实际还取决于渲染速度。它不是已经验证的严格锁步复现。
3. **执行。** 策略给世界净加速度参考，悬停参考为零；刚体插件按 `m(a_cmd-g)` 对应的推力和姿态响应执行，不能直接当速度发到 `cmd_vel`。这是简化刚体与传感器闭环，尚未包括电机/ESC、飞控估计器和真实无人机硬件。机体当前采用半径 0.15 m 球体，深度相机位于机体前方 0.16 m 以避免自遮挡；这些与训练中的椭球外观及中心渲染原点存在差异，应作为迁移条件记录。

## 参考入口

以下为版本和接口的官方参考入口；本轮未完成在线核验：

- ROS 2 Humble Ubuntu 安装：https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html
- Gazebo Fortress 与 ROS：https://gazebosim.org/docs/fortress/ros_installation/
- Gazebo Sim 6 API：https://gazebosim.org/api/gazebo/6/
- 论文：https://doi.org/10.1038/s42256-025-01048-0

本轮工具自动审批拒绝了官方外网目标访问，因当前授权未覆盖这些外网查询，因此版本/APIs 的最终可用性还要以 Ubuntu 的安装和编译结果确认。






