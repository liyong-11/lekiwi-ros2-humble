# LeKiwi ACT 数据采集 SOP

完整命令与参数见 [README](README.md#数据采集)。任务保持：抓红色方块→抬升→放入目标盒子→回起点。每人目标50条，默认每条最长25秒、复位10秒；front+wrist固定位置，物体/盒子位置固定。

1. 按runtime.json核对主臂/真机角色、标定、双相机和task；确认偏移、夹爪映射对应当前设备。
2. 启动 `bash /home/liyong/Projects/lekiwi-ros2-humble/ros2_ws/scripts/start.sh real`。不要同时运行直连teleop_direct或另一个主臂读取进程。
3. 调用 `/lekiwi/start_recording`，检查任务日志ready后开始。用主臂完成任务；启用底盘时键盘控制车体。
4. N/→结束并保存当前条；保存成功后才进入不录制的复位间隔。复位中摆回方块/机械臂，N/→可提前开始下一条。
5. R/←仅丢当前未保存条，复位后重录；复位中R无效。Q/Esc/停止服务保存有效片段后退出；不要断电代替正常停止。
6. 停止后等待任务退出和数据finalize，不要重复打开还在写入的目录。

数据是机械臂六维状态/动作、两路图像和独立的timing.*源时间列，底盘不进入训练。固定帧率timestamp用于视频/ACT，源时间列用于核验软件取样与命令配对；不代表曝光或电机执行同步。当前person1路径为 `/home/liyong/Projects/lekiwi-ros2-humble/data/lekiwi_person1`。换人同时改runtime.json的dataset_root和dataset_repo_id；训练自动跟随。四人分别使用person1、person2、person3、person4，不混用不同标定或相机布局。

新建采集时目录须不存在。中断后续采同一份含完整源时间的兼容六维数据，显式设resume_recording=true；程序会在连接硬件前检查已有数据和续采格式。episodes是包括已保存条数的总数。缺少源时间的旧六维数据和旧九维数据均需另开目录采集，不会补造时间或覆盖原数据。复位不是一条新数据，也不会删除上一条已保存记录。

训练前运行 `bash ros2_ws/scripts/train_act.sh --dry-run` 预览数据路径及输出命令，再正式训练；正式启动会检查全量数据的时间和索引。旧六维无源时间数据仅可显式使用--allow-legacy-untimed训练，无法验证其时间配对。每人的输出按数据集名分开。重复实验另指定--output_dir，恢复训练使用--resume指向该实验的train_config.json。
