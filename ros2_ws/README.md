# LeKiwi ROS2 Humble 封装

完整配置、标定、两种遥操入口、数据采集、ACT训练与推理命令见 [仓库README](../README.md)。

ROS2节点在Python3.10环境；硬件/LeRobot任务在独立Python3.12+环境。桥接层不导入LeRobot，不直接打开串口。

| 通道 | 命令/观测端口 |
|---|---|
| host | 5555 / 5556 |
| record | 5565 / 5566 |
| policy | 5575 / 5576 |
| mock | 5655 / 5656 |
| ROS主臂转发 | 5590 |

控制来源一次只选一个。记录和模型为机械臂六维；实体底盘由独立键盘命令控制，当前use_base=false。项目主臂转发和LeRobot内部协议保留生产时间与有效期，接收排队旧包不延长机械臂命令寿命。ROS控制默认要求源时间戳，无header的旧Twist/Float64命令默认不接收；需要临时兼容时，显式开启 `allow_legacy_unstamped_commands`，此时只能检查接收时间，不能识别上游排队旧消息的源年龄。

| 命令话题 | 类型 | 约束 |
|---|---|---|
| `/cmd_vel_stamped` | `geometry_msgs/msg/TwistStamped` | stamp为生产时间；frame_id为空或base_link；m/s、rad/s |
| `/arm/joint_commands` | `sensor_msgs/msg/JointState` | stamp为生产时间；臂关节为rad，gripper为0～100 |
| `/lekiwi/gripper/command_stamped` | `sensor_msgs/msg/JointState` | stamp为生产时间；name严格为[gripper]，position只有一个0～100值 |
| `/cmd_vel`、`/lekiwi/gripper/command` | `Twist`、`Float64` | 默认关闭，仅显式兼容模式接收 |

缺失、零值、过期或未来时间戳不会改写当前目标；切换控制源/解除急停前产生的命令不能重新生效。ROS发布者使用与真机一致的系统时钟；本项目真实硬件路径不使用仿真时间。每次生成新的控制目标时设置header.stamp，不能在转发排队旧命令时把时间改成当前时间。

例如在rclpy节点中发布底盘目标：

```python
from geometry_msgs.msg import TwistStamped
publisher = node.create_publisher(TwistStamped, "/cmd_vel_stamped", 1)
message = TwistStamped()
message.header.stamp = node.get_clock().now().to_msg()
message.header.frame_id = "base_link"
message.twist.linear.x = 0.1
publisher.publish(message)
```

若必须兼容旧的无header发布者，可在明确知道其局限后启用：

```bash
ros2 param set /lekiwi_bridge allow_legacy_unstamped_commands true
# 恢复要求源时间戳
ros2 param set /lekiwi_bridge allow_legacy_unstamped_commands false
```

观测和服务接口仍包括 /joint_states、/lekiwi/gripper/state、/camera/front/image_raw、/camera/wrist/image_raw、/lekiwi/base_velocity、/lekiwi/status、use_ros/record/policy、start/stop_recording、start/stop_policy、estop。完整源时间检查与数据集审计命令见[仓库README](../README.md#时间记录与配对检查)。

旋转关节ROS位置为rad，夹爪独立接口为0～100。底盘反馈为轮速估计，不是定位或里程计。此封装不包含导航、MoveIt或相机内参标定。

`/joint_states` 与两路 Image 的header使用各自的软件读取/取帧完成时间（同机单调时间换算为系统时间）；旧host缺少完整源时间时回退为桥接接收时间。`/lekiwi/status` 的 `observation_stamp_source` 会标明 `software_acquisition_end` 或 `bridge_receive_time`。底盘速度没有独立源时间，`base_velocity_stamp_source` 为 `bridge_receive_time`；夹爪反馈Float64本身没有header。以上都不代表相机曝光或电机执行时间。

急停和租约到期会撤销旧目标；位置关节请求实测位置保持，手腕速度模式请求零速。急停服务仅作用于经ROS桥接的路径；直连teleop_direct必须在其终端停止。

旧 verification/result-summary.json 记录的是此前代码和另一台Linux机器的历史验证，不代表当前改动已做过真机测试。
