# CyberDog Race Code — 代码功能文档

> 自动生成于 2026-05-31 | 基于目录 `/home/kevinmu/xiaomibei/xiaomi_ws/src/cyberdog_race_code/`

---

## 目录结构概览

```
cyberdog_race_code/
├── README.md                              # 启动说明
├── pose_viewer.py                         # 姿态调试观测器
├── poze.json                              # 姿态序列配置文件
├── rotate_imu.py                          # IMU 旋转调试工具
├── runner.py                              # LCM 通信与指令持续发送模块
├── task_all.py                            # 全部比赛任务的整合入口
├── task4change.md                         # 任务4 重写需求/问题记录
├── detect/                                # 视觉/传感器检测模块
│   ├── ball.py                            # 球体检测 (蓝/橙/白)
│   ├── black_cylinder.py                  # 黑色圆柱体检测
│   ├── blue_block.py                      # 蓝色方块检测
│   ├── dashed_line.py                     # 虚线检测 (左右侧)
│   ├── gray_bar.py                        # 灰色限高杆检测
│   ├── imu.py                             # IMU 惯性测量单元读取
│   ├── lidar.py                           # 激光雷达距离读取
│   ├── lidar_bar.py                       # 激光雷达横杆检测
│   └── yellowline.py                      # 黄色线条检测
├── lcmt/                                  # LCM 通信协议定义
│   ├── localization_lcmt.py               # 定位信息 LCM 类型
│   ├── robot_control_cmd_lcmt.py          # 机器人控制指令 LCM 类型
│   └── robot_control_response_lcmt.py     # 机器人控制响应 LCM 类型
├── move/                                  # 运动控制模块
│   └── follow.py                          # 黄线循迹导航器
└── task_docs/                             # 任务相关文档
    ├── log.txt                            # 底层代码修改日志
    └── 地形检测宏.md                       # 地形检测宏 USE_TERRAIN_DETECTER 说明
```

---

## 根目录文件

### `README.md`

**整体用途**：项目启动说明文档。

**内容概要**：
- 启动 Gazebo 仿真环境的命令
- 进入比赛代码空间的路径

---

### `pose_viewer.py`

**整体用途**：机器人姿态调试工具。用于通过命令行参数或 JSON 序列文件设置机器人姿态（位置、RPY角、步高等），并通过 LCM 持续发送控制指令，在仿真中观察机器人的实际姿态效果。

| 函数 | 功能说明 |
|------|----------|
| `parse_vec(text, count, name)` | 将逗号分隔的字符串解析为指定长度的浮点数列表 |
| `coerce_vec(value, count, name, default)` | 统一处理向量参数：支持字符串、列表/元组或 None（使用默认值） |
| `load_sequence(path)` | 从 JSON 文件加载姿态序列（支持 `{"steps": [...]}` 格式或纯数组格式） |
| `parse_args()` | 解析命令行参数：mode、gait_id、pos_des、rpy_des、vel_des、step_height、duration、hold、sequence 等 |
| `apply_step(runner, msg, step, defaults, rate_hz)` | 执行单个姿态步骤：按 step 覆盖 msg 字段，在 hold 时间内持续发送指令 |
| `main()` | 主流程：创建 Runner → 站立初始化 → 按序列或参数逐步执行 → 最后恢复站立并停止 |

---

### `poze.json`

**整体用途**：姿态序列配置文件，定义了三组姿态步骤。

**内容**：一个 JSON 数组，包含 3 个步骤对象，每个步骤定义了 `mode`、`gait_id`、`pos_des`（身高）、`rpy_des`、`duration_ms`、`hold`。

---

### `rotate_imu.py`

**整体用途**：IMU 旋转调试工具。用于控制机器人原地旋转到指定角度（或持续旋转），同时实时打印 IMU 的航向角、角速度和线加速度数据。

| 函数 | 功能说明 |
|------|----------|
| `parse_args()` | 解析命令行参数：目标角度、PD参数、转速限制、容差等 |
| `main()` | 主流程：站立初始化 → 模式11慢跑 → 创建 ImuReader 节点 → 如无目标角度则持续旋转打印，否则自动转向目标角度 → 最后停止 |

**内部闭包**：
- `send_vel(vx, vy, vyaw)` — 发送速度指令
- `print_imu()` — 打印当前 IMU 数据

---

### `runner.py`

**整体用途**：机器人控制指令的 LCM 通信模块。以单独线程高频持续发送控制指令，提供线程安全的 `send_cmd` 接口供外部更新指令内容。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 初始化 LCM 发布通道 (`udpm://239.255.76.67:7671`)，创建 `Cyberdog_Runner` 并启动后台发送线程 |
| `send_publish()` | 后台线程循环体：每 5ms 检查一次，每累计 20 次延迟计数后发送 LCM 消息（通过 `delay_cnt` 实现防抖/节流） |
| `send_cmd(msg)` | （外部调用）线程安全地更新当前指令消息，将 `delay_cnt` 置 50 以立即触发下一次发送 |
| `stop()` | 停止发送线程，等待线程结束 |

---

### `task_all.py`

**整体用途**：全部比赛任务的整合入口。包含任务1~5的实现，支持链式运行模式。

#### 内部辅助函数

| 函数 | 功能说明 |
|------|----------|
| `_get_runner()` | 获取全局共享的 `Cyberdog_Runner` 实例（懒初始化） |
| `_stop_runner()` | 停止并清理全局 Runner |
| `_should_stop_after(task_name)` | 判断指定任务后是否需要停止 Runner |
| `_should_exit_after()` | 判断是否退出进程 |
| `_start_executor(nodes)` | 创建 ROS2 多线程执行器并启动线程旋转 |
| `_shutdown_executor(executor, spin_thread)` | 关闭执行器和旋转线程 |
| `send_vel(runner, msg, vx, vy, vyaw, duration)` | 向 Runner 发送速度指令，可选持续一定时间 |
| `move_with_pose(runner, msg, mode, gait_id, vx, vy, vyaw, height, pitch, duration, loop_dt)` | 同时设置运动模式和姿态（身高、俯仰），再发送速度指令 |
| `_stand_init(step_height, duration)` | 初始化站立：mode=12, gait_id=0，等待指定时间 |
| `rotate_with_imu(imu, runner, msg, angle_deg, loop_dt, kp, kd, max_rate, min_rate, timeout)` | 基于 IMU 的 PD 控制自动旋转到指定角度 |
| `_finalize_task(task_name, runner, msg, executor, spin_thread, set_stand)` | 任务收尾工作：停止运动、关闭执行器、停止 Runner |

#### 任务函数

| 函数 | 功能说明 |
|------|----------|
| `task1()` | **任务1**：黄线循迹 + 蓝球检测。沿黄线行走，当在视野中央 ROI 内发现蓝球且雷达距离≤0.3m 时停止 |
| `task1_2()` | **任务1_2**：横向搜索蓝球。先转140度→前进1.5s→转回0度→向左平移，当蓝球在视野竖直中央时停止 |
| `task2()` | **任务2**：识别并处理蓝色/橙色球。左右平移扫描，发现球后根据距离微调，橙色球需撞击处理，累计处理16个球或4个橙球后结束。特定球号触发转向/重新定位 |
| `task2_3()` | **任务2_3**：黄线定位过渡。方向转90度→前进直到黄线到视野下3/4→转150度→前进或黄线靠下→转回90度 |
| `task3()` | **任务3**：黄线循迹 16 秒 |
| `task3_4()` | **任务3_4**：黄线定位过渡。转180度→前进直到黄线到视野下3/4→转90度 |
| `task4()` | **任务4**：三通道障碍物任务。依次处理3个通道：进入通道→避障→识别目标→撞击→转-90度→返回→出通道（黄线判断）→转90度→右移至下一个通道 |
| `task5()` | **任务5**：黄线循迹 14 秒 → 转180度 → 再循迹 53 秒 → 模式16步态切换 |

#### task4 内部闭包

| 闭包 | 功能说明 |
|------|----------|
| `_target_centered(target)` | 判断目标是否在图像水平中心（容忍度 front_center_tolerance=140px） |
| `_detect_front_target()` | 检测前方目标类型：结合雷达距离和视觉（蓝色球/白色球/黑色圆柱），返回目标名称和距离 |
| `_hit_target(target_name, channel_label)` | 撞击目标：白色球需蹲下，其他正常撞击；先向前撞再后退 |
| `_choose_blue_bypass_vy(dashed_status)` | 根据左右虚线状态选择绕行蓝色方块的方向 |
| `_avoid_channel_obstacle(channel_label, phase_label, obstacle_kind)` | 通道内避障逻辑：限高杆→蹲下通过、蓝色方块→检测虚线选择侧移方向 |

---

### `task4change.md`

**整体用途**：任务4 重写的需求文档，记录了赛题要求、当前代码分析及问题。

**关键信息**：
- 描述了任务4整体流程（三个通道、进→撞→退→出→移位）
- 三种目标物：蓝球、白球、黑色圆柱（识别与撞击方式）
- 两种障碍物：限高杆、蓝色方块（避障逻辑含虚线判断）
- 已知问题：识别不到黑色圆柱、rpy_des/pos_des 在 mode=11, gait_id=27 时无效

---

## `detect/` — 视觉/传感器检测模块

### `detect/ball.py`

**整体用途**：彩色球体检测 ROS2 节点。订阅 `/camera/color/image_raw`，通过 HSV 色域分割分别检测蓝球、橙球和白球。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 创建 `ball_detector_node`，订阅彩色图像话题，初始化三色球状态字典 |
| `image_callback(msg)` | 每帧回调：BGR→HSV → 分别对蓝/橙/白色做 inRange 掩膜 → 调用 `find_ball()` 提取球体信息 → 每50帧打印一次日志 |
| `find_ball(mask)` | 球体检测核心算法：形态学开闭降噪 → 方法1：霍夫圆检测(HoughCircles，minRadius=100, maxRadius=250) → 方法2：轮廓检测(用圆度和面积过滤) → 返回面积最大的候选球 |
| `get_ball_status()` | 返回 `(blue_ball, orange_ball)` 状态字典 |
| `get_white_ball()` | 返回白色球状态字典 |
| `get_all_balls()` | 返回 `(blue_ball, orange_ball, white_ball)` 三元组 |

---

### `detect/black_cylinder.py`

**整体用途**：黑色圆柱体检测 ROS2 节点。通过低亮度 HSV 掩膜和轮廓分析检测黑色圆柱。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 创建 `black_cylinder_detector_node`，订阅彩色图像 |
| `image_callback(msg)` | BGR→HSV → inRange 低亮度(0~60) → 形态学开闭 → 轮廓过滤（面积、长宽比 1.8~3.8、extent≥0.5、中心位置≥图像35%）→ 选出面积最大的候选 → 存入 `self.cylinder` |
| `get_cylinder_status()` | 返回圆柱体检测状态字典（含 found, x, y, r, area, w, h, aspect, extent, image_w, image_h） |

---

### `detect/blue_block.py`

**整体用途**：蓝色方块检测 ROS2 节点。检测视野中出现的蓝色方块，返回最多前 2 个最大的候选。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 创建 `blue_block_detector_node`，订阅彩色图像 |
| `image_callback(msg)` | BGR→HSV → 蓝色 inRange([90,70,70]~[130,255,255]) → 形态学开闭 → 轮廓过滤（面积、长宽比 0.6~1.8）→ 按面积排序保留前 2 个 |
| `get_blocks_status()` | 返回蓝色方块状态：`count`（数量）、`blocks`（列表）、`image_w/h` |

---

### `detect/dashed_line.py`

**整体用途**：虚线检测 ROS2 节点。检测图像下方 ROI 区域左右侧的黄色/白色虚线。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 创建 `dashed_line_detector_node`，初始化左右虚线状态 |
| `_is_dashed(roi)` | 判断 ROI 区域是否含虚线：轮廓分段计数，≥3段认为是虚线 |
| `image_callback(msg)` | BGR→HSV → 黄色+白色 inRange 合并掩膜 → 取图像下55%区域 → 左右各40%宽度子区域分别检测虚线 |
| `get_dashed_status()` | 返回虚线状态：`left_dashed`、`right_dashed`、`left_count`、`right_count`、`image_w/h` |

---

### `detect/gray_bar.py`

**整体用途**：灰色限高杆检测 ROS2 节点。检测视野上方区域中出现的灰色横杆。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 创建 `gray_bar_detector_node`，订阅彩色图像 |
| `image_callback(msg)` | BGR→HSV → 灰色 inRange([0,0,80]~[180,50,190]) → 形态学开闭 → 只取图像上70%区域 → 轮廓过滤（面积、长宽比≥4、宽度≥图像30%、高度≤图像20%）→ 按面积×长宽比评分选最佳 |
| `get_bar_status()` | 返回限高杆检测状态字典（含 found, x, y, w, h, area, image_w, image_h） |

---

### `detect/imu.py`

**整体用途**：IMU 惯性测量单元读取 ROS2 节点。提供航向角计算和 PD 控制转向功能。

| 方法 | 功能说明 |
|------|----------|
| `__init__(topic_name)` | 创建 `imu_reader_node`，订阅 IMU 话题，初始化四元数/角速度/加速度缓存及线程锁 |
| `imu_callback(msg)` | IMU 数据回调：校验四元数范数→缓存姿态/角速度/加速度 |
| `is_ready()` | 线程安全地返回 IMU 是否已收到数据 |
| `get_orientation()` | 获取四元数 `(x, y, z, w)` |
| `get_angular_velocity()` | 获取角速度 `(x, y, z)` rad/s |
| `get_linear_acceleration()` | 获取线加速度 `(x, y, z)` m/s² |
| `get_yaw()` | 从四元数计算欧拉航向角 (rad) |
| `get_yaw_deg()` | 航向角 (deg) |
| `set_target_yaw(yaw_rad)` | 设置目标航向角 |
| `get_yaw_error(target_yaw)` | 计算目标航向角误差，自动归一化到 [-pi, pi] |
| `compute_yaw_rate(target_yaw, kp, kd, max_rate, min_rate)` | PD 控制计算航向角速度指令 |
| `turn_to(target_yaw_deg, kp, kd, max_rate, min_rate, tolerance_deg, stop_rate)` | 面向指定绝对角度的转向控制：返回角速度指令；到达目标（误差和角速度均在容差内）返回 0.0 |
| `_wrap_angle(angle)` | 静态方法：将角度归一化到 [-pi, pi] |
| `_quat_to_yaw(qx, qy, qz, qw)` | 静态方法：四元数→航向角 |

---

### `detect/lidar.py`

**整体用途**：激光雷达距离读取 ROS2 节点。同时尝试订阅 LaserScan（/scan）和 PointCloud2（/camera/depth/points）话题，获取前方最近障碍物距离。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 创建 `lidar_distance_reader_node`，订阅 /scan 和 /camera/depth/points |
| `pointcloud_callback(msg)` | 解析 PointCloud2 数据→中心区域（x:0~2m, y:±0.15m, z:±0.15m）过滤→取最近点距离 |
| `laserscan_callback(msg)` | 提取 LaserScan 中前方 ±30° 区域的最小距离值 |
| `pointcloud2_to_array(msg)` | 将 PointCloud2 二进制数据转为 numpy 数组 |
| `filter_center_points(points, width, height, max_dist)` | 过滤机器人前方中心区域的点 |
| `get_distance_to_ball()` | 返回当前存储的目标距离 (m)，或 None |

---

### `detect/lidar_bar.py`

**整体用途**：基于激光雷达的横杆/障碍物检测 ROS2 节点。通过左右两侧（20°~70°和-70°~-20°）雷达数据的骤降来判断前方是否有条形障碍物。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 创建 `lidar_bar_detector_node`，订阅 /scan，配置左右角度范围和骤降阈值 |
| `_sector_stats(ranges, angles, angle_min, angle_max)` | 计算指定角度扇区内有效距离的最小值和中位数 |
| `laserscan_callback(msg)` | 提取左右扇区的距离统计，判断是否同时出现距离骤降（最小值<中位数×0.6且差值>0.4m），若是则判定检测到横杆 |
| `get_bar_status()` | 返回横杆检测状态（含 left_min/med、right_min/med、avg_min、found） |

---

### `detect/yellowline.py`

**整体用途**：黄色线条检测 ROS2 节点。用于检测图像中黄色线条的位置和角度，支持全图和右侧 ROI 两种检测模式。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 创建 `yellow_line_detector_node`，订阅彩色图像，初始化线程锁 |
| `image_callback(msg)` | BGR→HSV → 黄色 inRange → ROI(下40%)形态学开闭 → Canny边缘检测 → HoughLinesP 直线检测 → 全图取最优线 → 右侧ROI再次检测 → 线程安全更新状态 |
| `get_line_status()` | 返回黄线检测状态：`found`（全视野）、`angle_deg`、`mid_x/y`、`roi_found`（右侧ROI）、`roi_mid_x/y`、`image_w/h` |

**内部闭包** `select_best(lines, score_center_x)` — 从候选直线中选择长度长且靠近评分中心的线，返回角度、中点坐标。

---

## `lcmt/` — LCM 通信协议定义

### `lcmt/localization_lcmt.py`

**整体用途**：LCM 定位消息类型定义（自动生成）。通过 `udpm://239.255.76.67:7667` 通道 `global_to_robot`，50Hz 频率发布。

**字段**：
| 字段 | 类型 | 含义 |
|------|------|------|
| `xyz` | float[3] | 机身位置 |
| `vxyz` | float[3] | 腿式里程计坐标系的机身线速度 |
| `rpy` | float[3] | 腿式里程计坐标系的机身欧拉角 |
| `omegaBody` | float[3] | 机身坐标系的机身角速度 |
| `vBody` | float[3] | 机身坐标系的机身线速度 |
| `timestamp` | int64_t | 时间戳 |

| 方法 | 功能说明 |
|------|----------|
| `encode()` | 序列化为二进制数据 |
| `decode(data)` | 从二进制反序列化 |
| `get_hash()` | 获取 LCM 类型哈希值 |

---

### `lcmt/robot_control_cmd_lcmt.py`

**整体用途**：机器人控制指令 LCM 消息类型定义（自动生成）。通过 LCM 通道 `robot_control_cmd` 发送。

**字段**：
| 字段 | 类型 | 含义 |
|------|------|------|
| `mode` | int8 | 运动模式 (11=慢跑/连续, 12=站立) |
| `gait_id` | int8 | 步态ID (27=行进控制) |
| `contact` | int8 | 接触状态 |
| `life_count` | int8 | 生命周期计数，每次发包+1模127 |
| `vel_des` | float[3] | 期望速度 (vx, vy, vyaw) |
| `rpy_des` | float[3] | 期望RPY角 (roll, pitch, yaw) |
| `pos_des` | float[3] | 期望位置 (x, y, z身高) |
| `acc_des` | float[6] | 期望加速度 |
| `ctrl_point` | float[3] | 控制点 |
| `foot_pose` | float[6] | 足端姿态 |
| `step_height` | float[2] | 左右腿步高 |
| `value` | int32 | 附加值 |
| `duration` | int32 | 持续时间 |

---

### `lcmt/robot_control_response_lcmt.py`

**整体用途**：机器人控制响应 LCM 消息类型定义（自动生成）。接收机器人执行状态的反馈。

**字段**：
| 字段 | 类型 | 含义 |
|------|------|------|
| `mode` | int8 | 当前运动模式 |
| `gait_id` | int8 | 当前步态 |
| `contact` | int8 | 接触状态 |
| `order_process_bar` | int8 | 指令处理进度 |
| `switch_status` | int8 | 切换状态 |
| `ori_error` | int8 | 姿态误差 |
| `footpos_error` | int16 | 足端位置误差 |
| `motor_error` | int32[12] | 12个电机的错误码 |

---

## `move/` — 运动控制模块

### `move/follow.py`

**整体用途**：黄线循迹导航 ROS2 节点。基于黄色车道线的视觉检测，通过左右车道线居中计算目标航向角，生成前向速度和旋转速度指令。

| 方法 | 功能说明 |
|------|----------|
| `__init__()` | 创建 `line_follower_node`，订阅彩色图像，初始化默认速度 (vx=0.4, vy=0, vyaw=0) |
| `image_callback(msg)` | BGR→HSV → 黄色 inRange → ROI(下50%) → 找轮廓排序 → 区分左右车道线 → 计算目标中心点 → PD 控制产生 vyaw → 根据偏离程度分级减速（偏离<40:0.4m/s, 40~120:0.3m/s, >120:0.2m/s） |
| `get_velocity()` | 返回当前计算出的 `(vx, vy, vyaw)` 期望速度 |

**核心算法**：
- 双侧有线 → 取左右车道线中心
- 仅左侧 → 目标 = 左线位置 + 半路宽
- 仅右侧 → 目标 = 右线位置 - 半路宽
- 半路宽自适应平滑更新（0.2指数平滑，限制 150~360px）

---

## `task_docs/` — 任务相关文档

### `task_docs/log.txt`

**整体用途**：底层 C++ 代码修改记录日志。

记录了在仿真底层代码中的修改，包括：
1. **2026/05/11** — 在 `gazebo.xacro` 加入 RGB 和 Depth 相机配置
2. **2026/05/13** — 多处底层控制参数修改：
   - `cyberdog2-ctrl-user-parameters.yaml`：禁用 WBC、放宽 RPY 限位、提高步高上限
   - `convex_mpc_loco_gaits.cpp`：取消步高限制、取消 RPY pitch 限制、允许外部控制身高、加速身高滤波响应
   - `safety_checker.cpp`：绕过安全检查，避免高步高被强制降级
   - `control_fsm.cpp`：注释悬空保护，避免地形剧变时锁死

### `task_docs/地形检测宏.md`

**整体用途**：`USE_TERRAIN_DETECTER` 编译宏的详细说明文档。

**核心要点**：
- 是 C++ 编译期宏，定义在 `convex_mpc_loco_gaits.cpp` 中
- 打开后启用地形估计 + 姿态/落脚补偿分支
- 配合 `TerrainEstimator` 使用，需要重新编译 `cyberdog_locomotion`
- 只在 locomotion(mode=11) 且特定步态范围时生效
- 有 60 次阈值计数后才正式启用补偿

---

## 代码之间的调用关系

```
task_all.py (任务入口, 调用所有任务)
├── runner.py → 通过 LCM 向机器人持续发送 control_cmd
├── move/follow.py (LineFollower) → 黄线循迹
├── detect/ball.py (BallDetector) → 球体检测
├── detect/imu.py (ImuReader) → IMU读取+转向控制
├── detect/lidar.py (LidarDistanceReader) → 距离读取
├── detect/lidar_bar.py (LidarBarDetector) → 横杆检测(未在task中使用)
├── detect/yellowline.py (YellowLineDetector) → 黄线检测
├── detect/gray_bar.py (GrayBarDetector) → 限高杆检测
├── detect/blue_block.py (BlueBlockDetector) → 蓝色方块检测
├── detect/dashed_line.py (DashedLineDetector) → 虚线检测
├── detect/black_cylinder.py (BlackCylinderDetector) → 黑色圆柱检测
└── lcmt/robot_control_cmd_lcmt.py → 控制指令LCM消息定义

pose_viewer.py → runner.py + robot_control_cmd_lcmt (姿态调试)
rotate_imu.py → runner.py + detect/imu.py (旋转调试)
```

所有检测节点均为独立的 ROS2 Node，通过 `MultiThreadedExecutor` 在单独线程中并发运行。
