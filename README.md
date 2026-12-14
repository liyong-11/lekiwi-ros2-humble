# LeKiwi：SO101 遥操、双相机采集与 ACT

本仓库针对 liyong 的真机配置：ROS2 Humble 使用 Python3.10，LeRobot 0.7.1 使用独立 Python3.12+ 环境。任务使用 front + wrist 两路相机；数据为 LeRobot v3.0，状态和动作只包含机械臂六个关节，底盘由键盘单独控制。

## 配置与设备

唯一运行配置是 `ros2_ws/config/runtime.json`。Linux 项目位置仍为 `/home/liyong/Projects/lekiwi-ros2-humble`，LeRobot Python 为 `/home/liyong/miniconda3/envs/lekiwi_act/bin/python`。

| 项目 | 当前值 |
|---|---|
| 真机串口 | by-id 尾号 `5C93151033`，`robot_id=lekiwi` |
| 主臂串口 | by-id 尾号 `5C94082806`，`leader_id=so101_leader1` |
| front | `/dev/video4`，输出 640×480，旋转180° |
| wrist | `/dev/video2`，输出 480×640，旋转90° |
| 相机格式 | YUYV，30 FPS |
| 控制 / 观测 | 60 Hz / 30 Hz |
| 底盘 | `use_base=false`：不注册和驱动轮电机；安装并启用底盘时才改为 true |

`use_base` 控制实际轮电机，不改变数据和模型的六维定义。`teleop_offset_path`、`teleop_gripper_map_path` 是相对 runtime.json 所在目录的路径。直连遥操、ROS 遥操和采集使用同一份映射；不要为录制另建一套偏移。

## 主从臂标定与对齐

先停止 host、遥操和采集，确保串口只有一个进程使用。以下命令在真机电脑执行：

```bash
cd /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/runtime
source /home/liyong/miniconda3/etc/profile.d/conda.sh
conda activate lekiwi_act

# 诊断先核对配置中的设备角色
python diag_leader_calib.py --config ../config/runtime.json
python diag_robot_calib.py --config ../config/runtime.json

# 主臂重新标定：保留本套硬件的低增益方案
python calibrate_leader_fixed.py --config ../config/runtime.json

# 两台臂摆成同样姿势，再测量并保存零位偏移
python align_and_save.py --config ../config/runtime.json

# 夹爪两端和中间点重新测量（仅在更换或重标定夹爪后需要）
python align_gripper.py --config ../config/runtime.json
python match_gripper_mid.py --config ../config/runtime.json
```

`fix_leader_calib.py --config ../config/runtime.json --dry-run` 只检查和打印拟使用的文件/设备，不打开串口。真正覆盖设备标定前应先核对该输出及备份。诊断、修复脚本从同一配置选择主臂/真机，不再使用历史硬编码串口。

## 遥操：选择一种入口

### 经 ROS2 遥操

终端1启动 host 与仲裁桥：

```bash
bash /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/scripts/start.sh real
```

终端2启动 ROS 主臂转发：

```bash
source /opt/ros/humble/setup.bash
source /home/liyong/Projects/lekiwi-ros2-humble/.venvs/ros2/bin/activate
source /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/install/setup.bash
python /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/runtime/teleop_ros_bridge.py
```

终端3读取主臂：

```bash
/home/liyong/miniconda3/envs/lekiwi_act/bin/python   /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/runtime/teleop_leader.py   --config /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/config/runtime.json
```

ROS 桥接路径的急停：

```bash
ros2 service call /lekiwi/estop std_srvs/srv/SetBool '{data: true}'
ros2 service call /lekiwi/estop std_srvs/srv/SetBool '{data: false}'
```

### 直连纯遥操

先停止前述 host/ROS 遥操/采集，直连进程独占两条串口：

```bash
/home/liyong/miniconda3/envs/lekiwi_act/bin/python   /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/runtime/teleop_direct.py   --config /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/config/runtime.json   --max-step 5
```

直连进程不经过 ROS 仲裁，`/lekiwi/estop` 对它无效；在直连终端 Ctrl+C 停止。启用底盘时，直连纯遥操始终给底盘零速；需要键盘底盘时使用采集/推理任务或 ROS 控制入口。

只有完整、有效的从臂反馈就绪后才下发第一笔目标；初始化失败会清理已打开设备。位置关节可用 `--max-step` 限制步进，`0` 关闭此项。手腕默认使用圆周角度差的速度闭环，`arm_velocity_max_deg_s=80`，不随 `--max-step` 提速。该80°/s是本机保留值，软件不宣称零物理延迟。

## 数据采集

使用 ROS host/桥接入口。先停止纯遥操的主臂读取进程，避免主臂串口被重复打开。

```bash
source /opt/ros/humble/setup.bash
source /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/install/setup.bash
ros2 service call /lekiwi/start_recording std_srvs/srv/Trigger '{}'
ros2 topic echo /lekiwi/status --once
```

服务返回成功代表子进程已创建；以任务日志中的 ready 和状态为准。需要本机可用的桌面键盘会话。

| 按键 | 正在录制 | 复位间隔 |
|---|---|---|
| N / → | 保存当前有效片段，进入复位 | 提前结束复位，开始下一条 |
| R / ← | 丢弃当前未保存片段，复位后重录 | 忽略，不删除已保存片段 |
| Q / Esc | 保存当前有效片段后退出 | 退出，已保存片段保留 |
| W/S、A/D、Z/X | 底盘前后、横移、旋转（use_base=true时） | 同左 |
| + 或 = / - | 升档 / 降档，每次按下只换一档 | 同左 |

流程固定为：录制有效片段 → 保存成功 → 不录制的手动复位间隔 → 下一条。复位间隔继续遥操，不自动把物体或机械臂恢复原位；最后一条不再复位。保存失败会终止，不进入下一条。读取异常会尝试保存此前合法数据并报告错误，不用旧画面填补时长。数据FPS是名义帧率：允许2%累计帧差加2帧起始抖动，日志报告实际控制频率和帧率；明显降频、断流或过期观测会终止并保留合法前缀。每条有效样本还必须通过下文的源时间检查。

默认保存到 `/home/liyong/Projects/lekiwi-ros2-humble/data/lekiwi_person1`，对应 `dataset_repo_id=local/lekiwi_person1`，不自动上传。状态/动作顺序均为 shoulder_pan、shoulder_lift、elbow_flex、wrist_flex、wrist_roll、gripper；前五项为角度，夹爪为0～100标定值。底盘速度不进入数据或模型。

```bash
ros2 service call /lekiwi/stop_recording std_srvs/srv/Trigger '{}'
```

停止后等待任务退出和 finalize 完成。新建采集时目标目录应不存在。续采已有六维且含完整源时间记录的数据时，设置 `resume_recording=true`；会在连接设备前校验相机、FPS、关节、源时间、实际数据列和续采文件引用。没有这些源时间列的旧六维数据请换新目录采集，不能补造时间后续采。`episodes` 是包含已保存条数的总上限，达到上限不再采集。旧九维数据不能直接续采，需另设新目录，旧数据不会被覆盖或删除。

## 时间记录与配对检查

LeRobot 原生 `timestamp` 仍为 `frame_index / fps`，供视频和 ACT 按固定帧率读取。它不是传感器的曝光时间。新增的 `timing.*` 列独立保存以下事件的单调时钟时间（数值列为 int64 纳秒）：

- front、wrist 各自的软件取帧起止时间；
- 从臂整组关节串口读取起止时间，以及客户端完成接收、解码的时间；
- 本行配对决策（同时是主臂读取开始）、主臂读取结束时间；
- 命令成功提交到本地 ZeroMQ 队列的起止时间。

每行保留时钟域，元数据保留格式版本、采集频率和实际使用的检查阈值。时间基于真机 Linux 的同次启动时钟；不拿两台电脑或不同启动的单调时钟直接相减。相机软件取帧时间不能证明曝光同步，命令队列提交时间也不能证明电机执行时间。

录制按“已经收到的完整观测 → 读取对应主臂目标 → 提交命令”配对。采集程序检查时间先后、观测年龄、各路时间偏差和命令链耗时；短暂超差或某一路尚未更新时跳过该行、保持控制循环，不使用重复画面补帧。持续超差导致帧率低于容差，或观测失效时，停止该次采集并按原有规则保存此前合法片段。双 USB 相机若需要曝光级同步，还需要相机和驱动提供硬件时间戳或触发支持。

离线检查已采数据（不连接机器人）：

```bash
PYTHONPATH=/home/liyong/Projects/lekiwi-ros2-humble/lerobot-lekiwi-act/src \
/home/liyong/miniconda3/envs/lekiwi_act/bin/python \
  /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/runtime/audit_alignment.py \
  /home/liyong/Projects/lekiwi-ros2-humble/data/lekiwi_person1 --json
```

检查成功返回退出码0；缺少源时间、时间损坏或偏差超限返回非0。训练前会检查全量样本的时间和索引；此检查不解码或检查视频内容。旧六维数据如仅缺少这次新增的源时间，可以显式使用 `train_act.sh --allow-legacy-untimed` 训练，并收到无法验证时间配对的提示；该选项不允许混合或损坏的时间列，也不兼容旧九维动作。

## 采集参数

修改 runtime.json：

| 字段 | 含义 | 默认 |
|---|---|---:|
| episodes | 目标总条数 | 50 |
| episode_time_s | 每条最长录制秒数 | 25 |
| reset_time_s | 两条间的非录制复位秒数 | 10 |
| fps | 数据帧率，必须匹配相机实际配置 | 30 |
| control_hz | 控制频率 | 60 |
| observation_hz | host观测发布频率 | 30 |
| task | 任务描述 | 抓取红色方块并放入盒子 |
| dataset_root / dataset_repo_id | 数据本地目录 / 数据标识 | person1 |
| resume_recording | 显式续采含完整源时间的兼容数据 | false |
| recording_alignment_max_skew_s | 各路取样完成时间允许的最大偏差 | 动态：min(age上限, 1/fps + 1/control_hz)，当前0.05秒 |
| recording_alignment_max_age_s | 最老源起点至决策及命令提交完成的年龄上限，两者均检查 | 动态：min(observation_timeout_s, 2/fps + 1/control_hz)，当前约0.0833秒 |
| recording_alignment_max_dispatch_s | 从配对决策到命令提交完成的最大耗时 | 动态：min(command_timeout_s, 1/fps + 1/control_hz)，当前0.05秒 |

三个 `recording_alignment_*` 字段可省略，默认随帧率计算；如显式填写，必须是有限正数且不能超过通信新鲜度上限，skew不能大于age。续采使用与该数据集一致的阈值和频率。提高阈值只会放宽检查，不能让传感器更同步。

换 person2 时同时改 dataset_root 和 dataset_repo_id。训练会读取它们；无需再改脚本中的 person1 字符串。

## ACT 训练与恢复

训练不需要启动机器人。先预览解析后的命令：

```bash
bash /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/scripts/train_act.sh --dry-run
```

开始训练和参数覆盖：

```bash
bash /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/scripts/train_act.sh

bash /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/scripts/train_act.sh   --steps=50000 --batch_size=4 --policy.optimizer_lr=0.00001
```

| 字段/参数 | 含义 |
|---|---|
| train_steps / --steps | 优化器更新次数，默认100000；不是epoch数 |
| train_batch_size / --batch_size | 每步样本数，默认8；影响显存 |
| train_device / --policy.device | 默认cuda，可按运行电脑改cpu |
| --policy.optimizer_lr | ACT学习率，默认0.00001 |
| --policy.chunk_size | 一次预测的动作数，默认100 |
| --policy.n_action_steps | 每次预测后执行的动作数，默认100，不大于chunk_size |

默认输出为 `<training_output_root>/<数据集名>/<train_job_name>`，当前是 `/home/liyong/Projects/lekiwi-ros2-humble/outputs/lekiwi_person1/lekiwi_act`。新训练不会覆盖已有输出；可通过 `--output_dir=新目录` 另开实验。

```bash
bash /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/scripts/train_act.sh   --resume /home/liyong/Projects/lekiwi-ros2-humble/outputs/lekiwi_person1/lekiwi_act/checkpoints/last/pretrained_model/train_config.json
```

续训默认沿用检查点的输出位置、步数、batch、设备和任务名；只有显式参数才覆盖。显式改到其他输出位置时，目标不能是已有实验目录。可用 `--config /路径/runtime.json` 选另一份采集/训练配置。ACT训练读取本地六维数据；首次使用预训练视觉骨干可能需要下载权重。

## ACT 推理

将 runtime.json 的 policy_path 设置为本次训练的 `checkpoints/last/pretrained_model`，然后启动 ROS host/桥接：

```bash
ros2 service call /lekiwi/start_policy std_srvs/srv/Trigger '{}'
ros2 service call /lekiwi/stop_policy std_srvs/srv/Trigger '{}'
```

模型必须来自上述六维关节定义，并与双相机名称、尺寸一致。程序在动作前检查模型维数和相机，关节顺序须沿用本仓库的数据定义。模型只控制手臂，启用底盘时键盘独立控制底盘。Q或停止请求会撤销后续策略动作，并独立请求底盘零速。

`policy_duration_s` 默认60秒。`policy_return_to_initial_position=true` 表示结束后按配置回启动时的机械臂姿态；回位期间底盘零速。设置为 false 可关闭回位。读取/写入故障时不继续自主回位。

## 构建与验证

```bash
bash /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/scripts/build.sh
bash /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/scripts/test.sh

# 只跑不依赖ROS图的单元/运行时软件测试
bash /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/scripts/test.sh --runtime-only
```

测试入口仅收集包内test目录及原生软件回归测试，不收集 runtime/test_wrist*.py。后者及标定/诊断工具是实机工具，不是可随意执行的自动化单测。代码同步到真机后需要重新构建并重启旧host/桥接/任务；新的源时间协议不能与未重启的旧进程混跑。
