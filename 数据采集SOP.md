# LeKiwi ACT 模仿学习 · 数据采集 SOP

> 任务：抓取方块 → 移动 → 放回（pick-place）
> 目标：每人采集 50 条 episode，用于 ACT 模仿学习训练与推理
> 参与者：4 人，数据按 person1 ~ person4 独立存放，便于分析"不同人采集差异"对训练的影响

---

## 一、任务定义（定稿）

| 项目 | 定义 |
|---|---|
| 操作对象 | 红色方块（积木），建议 3~5 cm，便于夹爪稳定夹持 |
| 目标区 | 一个小盒子 / 托盘（夹爪能精确放入，成功/失败更清晰） |
| 动作序列 | 起始位置 → 下降 → 夹取 → 抬升 → 平移 → 放入盒子 → 复位 |
| 单条时长 | 约 15~25 秒（`episode_time_s = 25`） |
| 复位时长 | 10 秒（`reset_time_s = 10`，摆放方块用，不录制） |

### 动作分解（7 步）

```
① 起始位置   机械臂停在方块上方固定起点
② 下降       夹爪对准方块下降
③ 夹取       夹爪闭合，夹住方块
④ 抬升       把方块提起
⑤ 平移       平移到目标盒子上方
⑥ 放下       下降，夹爪张开，方块落入盒子
⑦ 复位       机械臂回到起始位置
```

### 成功标准（黄金准则）

> **只靠 front + wrist 两个摄像头画面，你自己就能完成这个任务并判断做得对不对。**

满足这一条，任务才是可学习、可复现的。

---

## 二、数据目录规划

| 采集人 | 数据集目录 | `dataset_root` |
|---|---|---|
| 第 1 人（当前） | `data/lekiwi_person1` | `/home/liyong/Projects/lekiwi-ros2-humble/data/lekiwi_person1` |
| 第 2 人 | `data/lekiwi_person2` | `.../data/lekiwi_person2` |
| 第 3 人 | `data/lekiwi_person3` | `.../data/lekiwi_person3` |
| 第 4 人 | `data/lekiwi_person4` | `.../data/lekiwi_person4` |

> 换人采集时，只需修改 `runtime.json` 里的 `dataset_root` 和 `dataset_repo_id`，
> 并确认目标目录**不存在**（否则报 `Dataset already exists`）。

---

## 三、采集前置条件

1. 主臂 SO-101 接好 `/dev/ttyACM0`，上电，已标定
2. 真机 LeKiwi 接好 `/dev/ttyACM1`，上电，已标定
3. 摄像头 front=`/dev/video4`、wrist=`/dev/video2` 已接好
4. 红色方块 + 目标盒子摆好，位置固定（建议用胶带/标记点标出初始位置）
5. `runtime.json` 已配好（任务描述、episode 时长、数据目录）

---

## 四、采集操作步骤

### 第 1 步：启动真机协同

```bash
cd /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws
bash scripts/start.sh real
```

保持运行，看到 `Bridge ready` 和 `No command available` 即正常。

### 第 2 步：另开终端，启动录制

```bash
source /opt/ros/humble/setup.bash
source /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/install/setup.bash
ros2 service call /lekiwi/start_recording std_srvs/srv/Trigger '{}'
```

返回 `success=True` 即开始采集进程。

### 第 3 步：遥操作采集

- 用主臂控制机械臂，完成一次「抓取 → 放回 → 复位」
- 键盘控制底盘（如需移动车体）
- 每采完一条，把方块摆回初始位置（reset 的 10 秒内完成）

### 第 4 步：停止录制

```bash
ros2 service call /lekiwi/stop_recording std_srvs/srv/Trigger '{}'
```

### 第 5 步：查看采集进度

```bash
ros2 topic echo /lekiwi/status --once
```

查看数据落盘：

```bash
ls -la /home/liyong/Projects/lekiwi-ros2-humble/data/lekiwi_person1/
```

---

## 五、采集要点（保证数据质量）

1. **动作一致性**：每次抓取、移动、放回的节奏和幅度尽量一致
2. **方块位置固定**：每次摆在同一点
3. **摄像头固定**：采集过程中不要移动摄像头
4. **画面完整**：确认 front 能看到方块和盒子，wrist 能看到夹爪和方块
5. **不要只动夹爪**：让机械臂走完整轨迹，模型才能学到完整动作

---

## 六、常见问题

| 现象 | 原因 / 解决 |
|---|---|
| `Dataset already exists` | 数据目录已存在，换新的 `dataset_root` |
| 主臂标定不匹配 | 重新 `lerobot-calibrate` 主臂 |
| 录制中断 | 重新 `start_recording`，中途停止会保存已采集的 episode |
| 画面模糊/黑 | 检查摄像头连接，确认 front/wrist 路径正确 |

---

## 七、采集完成后的下一步

1. 训练 ACT 模型：
   ```bash
   cd /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws
   bash scripts/train_act.sh
   ```
   （脚本默认数据路径需与 `runtime.json` 一致，换人时记得同步修改）

2. 模型推理：
   - 把训练好的 `pretrained_model` 目录填进 `runtime.json` 的 `policy_path`
   - 调用 `/lekiwi/start_policy` 服务部署推理

3. 分析差异：
   - 分别用 person1~person4 的数据训练，对比模型效果
   - 观察"不同人采集差异"对训练结果的影响
